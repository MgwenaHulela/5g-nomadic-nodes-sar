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
B2 (`centroid_mh`, journal campaign, 23 Nov): the centroid follower (B1) with
the AI's midhaul protection and nothing learned: the same measured-midhaul
guard and the same feasibility rule (free-space estimate >= MH_MIN_SNR_DB, not
within MH_BAD_R of a measured bad spot). Target = the centroid at HOVER_AGL if
feasible, else the feasible point on a B2_STEP grid at HOVER_AGL nearest the
centroid, else stay. Re-evaluated on every call, as B1 is. AI vs B2 therefore
isolates what the learning adds beyond midhaul protection.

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
MH_BAD_R = 40.0              # midhaul guard: candidates this close (3-D, m) to a measured bad spot are infeasible
MH_GOOD_DB = 22.0            # midhaul guard: remember positions at or above this (as the explore arm)
MH_MIN_SNR_DB = 18.0         # gamma_min, the same for every moving arm (16 Nov): MCS0 (5 dB) + 13 dB margin
B2_AGL = 40.0                # B2 flies at B1's height (mission_runner.HOVER_AGL)
B2_STEP = 10.0               # B2 fallback grid around the centroid (m), out to CAND_R


class AiPolicy:
    def __init__(self, runner, variant="ai"):
        self.r = runner
        self.variant = variant
        self.model = None
        # LightGBM and the GP run in a clean helper interpreter (16 Nov): the
        # mission runner puts the system dist-packages first (Gazebo bindings),
        # and that old numpy breaks scikit-learn, which LightGBM imports.
        self.helper = _Helper(_model_path(variant)) if variant != "centroid_mh" else None     # B2 learns nothing
        if variant in ("ai", "ai_offline", "ai_lowo"):
            self.model = True
            self.feats = json.loads(Path(_report_path(variant)).read_text())["features"]
        self.X, self.y = [], []          # GP data: (dx, dy, agl) -> residual
        self.last_decision = 0.0
        self.pending = None              # (x_rel, predicted, t_start)
        self.target = None
        self.mh_good, self.guard, self.n_guard = None, False, 0     # midhaul guard state
        self.mh_bad = []
        self.mh_goods = []               # history of positions that measured >= MH_GOOD_DB (17 Nov)
        self.guard_arrive = None         # time the guarded UAV reached its safe point
        self.log = open(Path(runner.log_dir) / f"ai_{runner.a.run_id}.csv", "w")
        self.log.write("t,cx,cy,choice_dx,choice_dy,choice_agl,prior,gp_mean,gp_std,score,"
                       "observed_prev,n_cand_feasible,move_m\n")

    # ------------------------------------------------------------------
    def _prior(self, cur, cands, robots):
        if self.model is None:
            return np.full(len(cands), 0.5), np.full(len(cands), 0.5)
        rows, idx = [], []
        for ci, c in enumerate(cands):
            for name, (pos, kpi) in robots.items():
                f = robot_features(cur, c, pos, kpi)
                rows.append([f[k] for k in self.feats])
                idx.append(ci)
        p = self.helper.call({"op": "prior", "rows": rows})["p"]
        P = np.array(p).reshape(len(cands), len(robots))
        # (score prior, predicted team readiness on the observation's 0-1 scale)
        return P.mean(1) + FAIR * P.min(1), P.mean(1)

    def _gp(self, Xq):
        if self.variant == "ai_offline" or len(self.X) < 3:
            return np.zeros(len(Xq)), np.full(len(Xq), 0.3 if self.variant != "ai_offline" else 0.0)
        rep = self.helper.call({"op": "gp", "X": [list(map(float, x)) for x in self.X],
                                "y": [float(v) for v in self.y], "Xq": [list(map(float, x)) for x in Xq]})
        return np.array(rep["m"]), np.array(rep["s"])

    # ------------------------------------------------------------------
    def _safe_point(self, u):
        far = [g for g in self.mh_goods if math.dist(g, u[:3]) >= 5.0
               and all(math.dist(g, b) >= 5.0 for b in self.mh_bad)]
        return far[-1] if far else (self.mh_goods[0] if self.mh_goods else tuple(u[:3]))

    def choose(self):
        r = self.r
        now = time.time()
        with r.lock:
            u = r.pose.get("sar_uav")
            pos = {k: r.pose.get(r.model[k]) for k in r.robots}
        if not u or any(p is None for p in pos.values()):
            return r.uav_target
        # Midhaul guard (16 Nov), the same rule as the exploration arm: the
        # terrain-blind feasibility check cannot see buildings, so a measured
        # midhaul below MH_MIN_SNR_DB sends the UAV back to the last position
        # that measured >= MH_GOOD_DB; normal decisions resume once it is >= 22 dB
        # again (or >= 18 dB at that position). Checked on every call.
        snr = r.last_mh_snr
        if snr not in (None, ""):
            snr = float(snr)
            if snr >= MH_GOOD_DB:
                self.mh_good = tuple(u[:3])
                if self.mh_goods and math.dist(self.mh_goods[-1], self.mh_good) < 5.0:
                    self.mh_goods[-1] = self.mh_good
                else:
                    self.mh_goods.append(self.mh_good)
                if self.guard:
                    print(f"[ai] midhaul guard off: {snr:.1f} dB", flush=True)
                    self.guard, self.last_decision = False, 0.0
            elif self.guard and snr >= MH_MIN_SNR_DB and math.dist(u[:3], self.target) < 5.0:
                print(f"[ai] midhaul guard off at the safe point: {snr:.1f} dB", flush=True)
                self.guard, self.last_decision = False, 0.0
            elif (snr < MH_MIN_SNR_DB or self.guard) and self.mh_goods:
                # 17 Nov fix: the 22 dB reading can lag the UAV, so the last
                # "good" point may be the bad spot itself (urban ai_online s1
                # hovered there for 17 min). Go to the most recent good point
                # more than 5 m away; if a safe point still measures < 18 dB
                # 10 s after arrival, drop it and step further back.
                if not self.guard:
                    self.n_guard += 1
                    self.guard, self.pending, self.guard_arrive = True, None, None   # no GP update from a guarded spell
                    self.mh_bad.append(tuple(u[:3]))           # measured bad spot: avoid it from now on
                    self.target = self._safe_point(u)
                    print(f"[ai] midhaul {snr:.1f} dB < {MH_MIN_SNR_DB} dB: back to "
                          f"{tuple(round(v, 1) for v in self.target)} (guard #{self.n_guard})", flush=True)
                elif snr < MH_MIN_SNR_DB and math.dist(u[:3], self.target) < 5.0:
                    if self.guard_arrive is None:
                        self.guard_arrive = now
                    elif now - self.guard_arrive > 10.0:
                        self.mh_goods = [g for g in self.mh_goods if math.dist(g, self.target) >= 5.0]
                        self.mh_bad.append(tuple(u[:3]))
                        self.target, self.guard_arrive = self._safe_point(u), None
                        print(f"[ai] safe point still {snr:.1f} dB: back to "
                              f"{tuple(round(v, 1) for v in self.target)}", flush=True)
                return self.target
        if self.variant == "centroid_mh":
            return self._b2(u, pos, now)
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
        prior, pmean = self._prior(cur, cands, robots)
        gm, gs = self._gp(rel) if self.variant != "ai_offline" else (np.zeros(len(cands)), np.zeros(len(cands)))
        move = np.array([math.dist(cur, c) for c in cands])
        score = prior + gm + KAPPA * gs - MOVE_COST_PER_100M * move / 100.0
        gs_pos = getattr(r, "gs_xyz", None)
        feas = np.array([True] * len(cands))
        if gs_pos is not None and r.last_mh_snr not in (None, ""):
            feas = np.array([(midhaul_features(cur, c, gs_pos, r.last_mh_snr) or 99) >= MH_MIN_SNR_DB
                             for c in cands])
        for bad in self.mh_bad:                            # spots where the midhaul MEASURED < 18 dB
            feas &= np.array([math.dist(c, bad) >= MH_BAD_R for c in cands])
        feas[-1] = True                                    # staying is always allowed
        score = np.where(feas, score, -np.inf)
        best = int(np.argmax(score))
        if score[best] - score[-1] < HYST:
            best = len(cands) - 1
        self.target = cands[best]
        # GP residual target (fixed 16 Nov 22:35): observed team readiness (0-1)
        # minus the MODEL's predicted team readiness at the choice, on the same
        # scale; the GP's own correction is not part of the reference
        self.pending = (rel[best], float(pmean[best]), now)
        self.last_decision = now
        self.log.write(f"{now:.1f},{cx:.1f},{cy:.1f},{rel[best][0]:.0f},{rel[best][1]:.0f},{rel[best][2]:.0f},"
                       f"{prior[best]:.3f},{gm[best]:.3f},{gs[best]:.3f},{score[best]:.3f},"
                       f"{'' if obs is None else round(obs, 3)},{int(feas.sum())},{move[best]:.0f}\n")
        self.log.flush()
        return self.target

    # ------------------------------------------------------------------
    def _feasible(self, cur, cands):
        """The AI's midhaul feasibility rule (choose(), step 4), unchanged."""
        r = self.r
        feas = np.array([True] * len(cands))
        gs_pos = getattr(r, "gs_xyz", None)
        if gs_pos is not None and r.last_mh_snr not in (None, ""):
            feas = np.array([(midhaul_features(cur, c, gs_pos, r.last_mh_snr) or 99) >= MH_MIN_SNR_DB
                             for c in cands])
        for bad in self.mh_bad:
            feas &= np.array([math.dist(c, bad) >= MH_BAD_R for c in cands])
        return feas

    def _b2(self, u, pos, now):
        """B2: centroid following under the midhaul guard (see module doc)."""
        g = self.r.ground
        cur = tuple(u[:3])
        cx = float(np.mean([p[0] for p in pos.values()]))
        cy = float(np.mean([p[1] for p in pos.values()]))
        offs = np.arange(-CAND_R, CAND_R + 1e-6, B2_STEP)
        rel = [(dx, dy) for dx in offs for dy in offs]
        # plus the straight path from the UAV to the centroid, so that when the
        # whole grid is infeasible B2 still goes as far towards the team as
        # the midhaul allows instead of freezing
        n = int(math.hypot(cx - cur[0], cy - cur[1]) / B2_STEP)
        rel += [((cur[0] - cx) * k / max(n, 1), (cur[1] - cy) * k / max(n, 1)) for k in range(n + 1)]
        rel.sort(key=lambda o: math.hypot(*o))
        cands = [(cx + dx, cy + dy, g(cx + dx, cy + dy) + B2_AGL) for dx, dy in rel]
        feas = self._feasible(cur, cands)
        ok = np.flatnonzero(feas)
        if len(ok):
            i = int(ok[0])                                 # nearest feasible to the centroid (rel is sorted)
            self.target, how = cands[i], ("centroid" if i == 0 else "shifted")
        else:
            self.target, how = cur, "stay"
        if now - self.last_decision >= DECIDE_S or how != getattr(self, "_b2_how", None):
            self._b2_how = how
            self.last_decision = now
            dx, dy = (self.target[0] - cx, self.target[1] - cy)
            self.log.write(f"{now:.1f},{cx:.1f},{cy:.1f},{dx:.0f},{dy:.0f},{B2_AGL:.0f},,,,{how},,"
                           f"{int(feas.sum())},{math.dist(cur, self.target):.0f}\n")
            self.log.flush()
        return self.target


def _model_path(variant):
    """ai_lowo (E2, 23 Nov): AI-Full with a model trained WITHOUT the test
    world (scripts/ai/train_lowo.py), named by SAR_AI_MODEL; every other arm
    uses scripts/ai/model.txt."""
    if variant != "ai_lowo":
        return None
    import os
    p = os.environ.get("SAR_AI_MODEL", "")
    if not p or not Path(p).is_file():
        raise RuntimeError(f"ai_lowo needs SAR_AI_MODEL (a held-out model file), got {p!r}")
    return p


def _report_path(variant):
    p = _model_path(variant)
    return str(HERE / "model_report.json") if p is None else p[:-4] + "_report.json"


_POLICY = {}


def choose(runner):
    v = runner.a.policy
    if v not in _POLICY:
        _POLICY[v] = AiPolicy(runner, v)
    return _POLICY[v].choose()


class _Helper:
    """Pipe to `python3 ai_policy.py serve` (JSON lines), started once."""
    def __init__(self, model=None):
        import os
        import subprocess
        env = {k: v for k, v in os.environ.items() if k != "PYTHONPATH"}
        self.p = subprocess.Popen(["/usr/bin/python3", "-u", str(HERE / "ai_policy.py"), "serve"]
                                  + ([model] if model else []),
                                  stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, env=env)
        hello = json.loads(self.p.stdout.readline())
        if not hello.get("ready"):
            raise RuntimeError(f"ai helper failed: {hello}")
        print(f"[ai] helper up: {hello}", flush=True)

    def call(self, req):
        self.p.stdin.write(json.dumps(req) + "\n")
        self.p.stdin.flush()
        rep = json.loads(self.p.stdout.readline())
        if "error" in rep:
            raise RuntimeError(f"ai helper: {rep['error']}")
        return rep


def serve():
    """Clean-interpreter side: offline model (LightGBM) and GP correction."""
    import sys
    import lightgbm as lgb
    from sklearn.gaussian_process import GaussianProcessRegressor
    from sklearn.gaussian_process.kernels import RBF, WhiteKernel, ConstantKernel
    mfile = sys.argv[2] if len(sys.argv) > 2 else str(HERE / "model.txt")
    model = lgb.Booster(model_file=mfile)
    print(json.dumps({"ready": True, "model": mfile, "model_trees": model.num_trees(), "numpy": np.__version__}),
          flush=True)
    for line in sys.stdin:
        try:
            req = json.loads(line)
            if req["op"] == "prior":
                out = {"p": model.predict(np.array(req["rows"], float)).tolist()}
            elif req["op"] == "gp":
                k = ConstantKernel(0.1) * RBF(length_scale=[60.0, 60.0, 25.0]) + WhiteKernel(0.02)
                gp = GaussianProcessRegressor(kernel=k, normalize_y=False, optimizer=None)
                gp.fit(np.array(req["X"]), np.array(req["y"]))
                m, s = gp.predict(np.array(req["Xq"]), return_std=True)
                out = {"m": m.tolist(), "s": s.tolist()}
            else:
                out = {"error": f"unknown op {req['op']}"}
        except Exception as e:                                  # noqa: BLE001
            out = {"error": repr(e)}
        print(json.dumps(out), flush=True)


if __name__ == "__main__":
    import sys
    if len(sys.argv) >= 2 and sys.argv[1] == "serve":
        serve()
