"""Live UAV placement policy (arms: ai, ai_offline, ai_online).

Every DECIDE_S seconds:
  1. candidates: offsets around the team's GPS centroid (+-CAND_R m, grid
     CAND_STEP) x altitudes ALTS (AGL; the flight controller's terrain
     following), plus "stay where I am";
  2. offline model (scripts/ai/model.txt, train.py): P(robot ready in
     HORIZON_S | features) for each robot and candidate; candidate prior =
     mean over robots + FAIR x min over robots;
  3. online correction: a Gaussian process over (dx, dy, AGL) relative to
     the centroid, fitted to (observed all-robot readiness over the last dwell)
     minus (what the prior predicted there); UCB bonus KAPPA x std;
  4. hard constraint: predicted midhaul SNR >= MH_MIN_SNR_DB (free-space
     change from the MEASURED current SNR; terrain-blind);
  5. movement cost; move only if the score gain exceeds HYST.
Variants: ai_offline = steps 1,2,4,5 (no GP); ai_online = steps 1,3,4,5 with
a flat prior (GP from scratch).

The policy sees only runner.last_kpi (measured KPIs), GPS positions and the
measured midhaul SNR; never the channel log or world geometry.
"""
import json
import math
import time
from pathlib import Path

import numpy as np

from features import robot_features, midhaul_features

HERE = Path(__file__).resolve().parent
DECIDE_S = 15.0
CAND_R, CAND_STEP = 90.0, 30.0
ALTS = (30.0, 45.0, 60.0, 80.0)
FAIR = 0.5
KAPPA = 0.15
MOVE_COST_PER_100M = 0.03
HYST = 0.03
MH_MIN_SNR_DB = 9.0          # MCS0 threshold (5 dB) + 4 dB margin (scripts/midhaul.py)


class AiPolicy:
    def __init__(self, runner, variant="ai"):
        self.r = runner
        self.variant = variant
        self.model = None
        if variant in ("ai", "ai_offline"):
            import lightgbm as lgb
            self.model = lgb.Booster(model_file=str(HERE / "model.txt"))
            self.feats = json.loads((HERE / "model_report.json").read_text())["features"]
        self.X, self.y = [], []          # GP data: (dx, dy, agl) -> residual
        self.last_decision = 0.0
        self.pending = None              # (x_rel, predicted, t_start)
        self.target = None
        self.log = open(Path(runner.log_dir) / f"ai_{runner.a.run_id}.csv", "w")
        self.log.write("t,cx,cy,choice_dx,choice_dy,choice_agl,prior,gp_mean,gp_std,score,"
                       "observed_prev,n_cand_feasible,move_m\n")

    # ------------------------------------------------------------------
    def _prior(self, cur, cands, robots):
        if self.model is None:
            return np.full(len(cands), 0.5)
        rows, idx = [], []
        for ci, c in enumerate(cands):
            for name, (pos, kpi) in robots.items():
                f = robot_features(cur, c, pos, kpi)
                rows.append([f[k] for k in self.feats])
                idx.append(ci)
        p = self.model.predict(np.array(rows, float))
        P = np.array(p).reshape(len(cands), len(robots))
        return P.mean(1) + FAIR * P.min(1)

    def _gp(self, Xq):
        if self.variant == "ai_offline" or len(self.X) < 3:
            return np.zeros(len(Xq)), np.full(len(Xq), 0.3 if self.variant != "ai_offline" else 0.0)
        from sklearn.gaussian_process import GaussianProcessRegressor
        from sklearn.gaussian_process.kernels import RBF, WhiteKernel, ConstantKernel
        k = ConstantKernel(0.1) * RBF(length_scale=[60.0, 60.0, 25.0]) + WhiteKernel(0.02)
        gp = GaussianProcessRegressor(kernel=k, normalize_y=False, optimizer=None)
        gp.fit(np.array(self.X), np.array(self.y))
        m, s = gp.predict(np.array(Xq), return_std=True)
        return m, s

    # ------------------------------------------------------------------
    def choose(self):
        r = self.r
        now = time.time()
        with r.lock:
            u = r.pose.get("sar_uav")
            pos = {k: r.pose.get(r.model[k]) for k in r.robots}
        if not u or any(p is None for p in pos.values()):
            return r.uav_target
        if self.target is not None and now - self.last_decision < DECIDE_S:
            return self.target
        # 1. outcome of the previous decision -> GP data
        obs = None
        if self.pending is not None and r.ready_hist:
            recent = [n for t, n in r.ready_hist if t >= self.pending[2] + 5.0]
            if recent:
                obs = float(np.mean(recent)) / len(r.robots)
                self.X.append(self.pending[0])
                self.y.append(obs - self.pending[1])
        cx = float(np.mean([p[0] for p in pos.values()]))
        cy = float(np.mean([p[1] for p in pos.values()]))
        g = r.ground
        cur = tuple(u[:3])
        cands, rel = [], []
        offs = np.arange(-CAND_R, CAND_R + 1e-6, CAND_STEP)
        for dx in offs:
            for dy in offs:
                for a in ALTS:
                    x, y = cx + dx, cy + dy
                    cands.append((x, y, g(x, y) + a))
                    rel.append((dx, dy, a))
        cur_agl = cur[2] - g(cur[0], cur[1])
        cands.append(cur)
        rel.append((cur[0] - cx, cur[1] - cy, cur_agl))
        robots = {k: ((p[0], p[1], p[2]), r.last_kpi.get(k, {})) for k, p in pos.items()}
        prior = self._prior(cur, cands, robots)
        gm, gs = self._gp(rel) if self.variant != "ai_offline" else (np.zeros(len(cands)), np.zeros(len(cands)))
        move = np.array([math.dist(cur, c) for c in cands])
        score = prior + gm + KAPPA * gs - MOVE_COST_PER_100M * move / 100.0
        gs_pos = getattr(r, "gs_xyz", None)
        feas = np.array([True] * len(cands))
        if gs_pos is not None and r.last_mh_snr not in (None, ""):
            feas = np.array([(midhaul_features(cur, c, gs_pos, r.last_mh_snr) or 99) >= MH_MIN_SNR_DB
                             for c in cands])
        feas[-1] = True                                    # staying is always allowed
        score = np.where(feas, score, -np.inf)
        best = int(np.argmax(score))
        if score[best] - score[-1] < HYST:
            best = len(cands) - 1
        self.target = cands[best]
        self.pending = (rel[best], float(prior[best] + gm[best]), now)
        self.last_decision = now
        self.log.write(f"{now:.1f},{cx:.1f},{cy:.1f},{rel[best][0]:.0f},{rel[best][1]:.0f},{rel[best][2]:.0f},"
                       f"{prior[best]:.3f},{gm[best]:.3f},{gs[best]:.3f},{score[best]:.3f},"
                       f"{'' if obs is None else round(obs, 3)},{int(feas.sum())},{move[best]:.0f}\n")
        self.log.flush()
        return self.target


_POLICY = {}


def choose(runner):
    v = runner.a.policy
    if v not in _POLICY:
        _POLICY[v] = AiPolicy(runner, v)
    return _POLICY[v].choose()
