"""Standards-governed large-scale channel for the 3GPP worlds (sar_g3_*).

The user's governing table (14 Nov 2026):

  1 rural flat/open      3GPP TR 38.901 RMa
  2 hilly/mountainous    RMa base + terrain blockage and diffraction
                         (ITU-R P.526 Bullington over the terrain profile)
  3 urban                TR 38.901 UMa (UAV above the rooftops) or UMi street
                         canyon (UAV below them), LoS/NLoS from the buildings
  4 indoor / damaged     TR 38.901 O2I building penetration (low- or high-loss)
                         + an extra attenuation that is swept (rubble)
  5 forest               ITU-R P.833 vegetation attenuation on an RMa base

LoS/NLoS is decided DETERMINISTICALLY by the world's geometry (scripts/
world_geom.py), the site-specific option 38.901 allows, not by the
LoS-probability tables: those are fitted for ground base stations and would
be wrong for a UAV-borne one. Everything here is a pure function of geometry
plus a shadow-fading state; the bridge adds fast fading with the scenario's
K-factor.

Formula sources (verify every [VERIFY] against the standard text before the
paper quotes it):
  38.901 V17.0.0 Table 7.4.1-1 (path loss), Table 7.5-6 (K-factor, shadow
  fading decorrelation distance), clause 7.4.3 (O2I penetration);
  ITU-R P.526-15 clause 4.5 (Bullington), clause 4.1 (J(v));
  ITU-R P.833-10 clause 2 (vegetation, one terminal in woodland).

Known limit: 38.901 UMa/UMi/RMa formulas are specified for BS heights of
about 10-35 m (RMa up to 150 m); the UAV flies 20-120 m. RMa covers it; for
UMa/UMi the formulas are used outside their nominal h_BS and this is stated
as a limitation [VERIFY wording].
"""
import math
import random

C = 299_792_458.0


def _log(x):
    return math.log10(max(x, 1e-9))


# ── TR 38.901 Table 7.4.1-1 ──────────────────────────────────────────────────
def pl_rma(d2d, d3d, h_bs, h_ut, fc_ghz, los, h_bld=5.0, w_street=20.0):
    """RMa path loss (dB) and shadow-fading sigma (dB). [VERIFY Table 7.4.1-1]"""
    d3d = max(d3d, 10.0)
    fc_hz = fc_ghz * 1e9
    d_bp = 2 * math.pi * h_bs * h_ut * fc_hz / C

    def pl1(d):
        return (20 * _log(40 * math.pi * d * fc_ghz / 3)
                + min(0.03 * h_bld ** 1.72, 10) * _log(d)
                - min(0.044 * h_bld ** 1.72, 14.77) + 0.002 * _log(h_bld) * d)

    if d2d <= d_bp:
        pl_los, sig = pl1(d3d), 4.0
    else:
        pl_los, sig = pl1(d_bp) + 40 * _log(d3d / d_bp), 6.0
    if los:
        return pl_los, sig
    pl_n = (161.04 - 7.1 * _log(w_street) + 7.5 * _log(h_bld)
            - (24.37 - 3.7 * (h_bld / h_bs) ** 2) * _log(h_bs)
            + (43.42 - 3.1 * _log(h_bs)) * (_log(d3d) - 3)
            + 20 * _log(fc_ghz) - (3.2 * (_log(11.75 * h_ut)) ** 2 - 4.97))
    return max(pl_los, pl_n), 8.0


def _bp_prime(h_bs, h_ut, fc_ghz, h_e=1.0):
    return 4 * (h_bs - h_e) * (h_ut - h_e) * fc_ghz * 1e9 / C


def pl_uma(d2d, d3d, h_bs, h_ut, fc_ghz, los):
    """UMa path loss and sigma. [VERIFY Table 7.4.1-1; h_E = 1 m for h_UT < 13 m]"""
    d3d = max(d3d, 10.0)
    d_bp = _bp_prime(h_bs, h_ut, fc_ghz)
    if d2d <= d_bp:
        pl_los = 28.0 + 22 * _log(d3d) + 20 * _log(fc_ghz)
    else:
        pl_los = (28.0 + 40 * _log(d3d) + 20 * _log(fc_ghz)
                  - 9 * _log(d_bp ** 2 + (h_bs - h_ut) ** 2))
    if los:
        return pl_los, 4.0
    pl_n = 13.54 + 39.08 * _log(d3d) + 20 * _log(fc_ghz) - 0.6 * (h_ut - 1.5)
    return max(pl_los, pl_n), 6.0


def pl_umi(d2d, d3d, h_bs, h_ut, fc_ghz, los):
    """UMi street canyon path loss and sigma. [VERIFY Table 7.4.1-1]"""
    d3d = max(d3d, 10.0)
    d_bp = _bp_prime(h_bs, h_ut, fc_ghz)
    if d2d <= d_bp:
        pl_los = 32.4 + 21 * _log(d3d) + 20 * _log(fc_ghz)
    else:
        pl_los = (32.4 + 40 * _log(d3d) + 20 * _log(fc_ghz)
                  - 9.5 * _log(d_bp ** 2 + (h_bs - h_ut) ** 2))
    if los:
        return pl_los, 4.0
    pl_n = 35.3 * _log(d3d) + 22.4 + 21.3 * _log(fc_ghz) - 0.3 * (h_ut - 1.5)
    return max(pl_los, pl_n), 7.82


# Table 7.5-6: Rician K (dB, LoS mean) and shadow-fading decorrelation (m).
# [VERIFY Table 7.5-6]
K_DB = {"RMa": 7.0, "UMa": 9.0, "UMi": 9.0}
SF_DCORR_M = {("RMa", True): 37.0, ("RMa", False): 120.0,
              ("UMa", True): 37.0, ("UMa", False): 50.0,
              ("UMi", True): 10.0, ("UMi", False): 13.0}


# ── TR 38.901 clause 7.4.3: O2I building penetration ─────────────────────────
def o2i_loss(fc_ghz, d_in_m, model="low"):
    """Mean O2I loss PL_tw + PL_in (dB) and its sigma. [VERIFY Table 7.4.3-1/-2]"""
    l_glass = 2 + 0.2 * fc_ghz
    l_irr = 23 + 0.3 * fc_ghz
    l_conc = 5 + 4 * fc_ghz
    if model == "low":
        tw = 5 - 10 * _log(0.3 * 10 ** (-l_glass / 10) + 0.7 * 10 ** (-l_conc / 10))
        sig = 4.4
    else:
        tw = 5 - 10 * _log(0.7 * 10 ** (-l_irr / 10) + 0.3 * 10 ** (-l_conc / 10))
        sig = 6.5
    return tw + 0.5 * d_in_m, sig


# ── ITU-R P.526-15: knife-edge and Bullington ────────────────────────────────
def knife_edge_j(nu):
    """J(nu) (dB), P.526 eq. (31); 0 for nu <= -0.78. [VERIFY]"""
    if nu <= -0.78:
        return 0.0
    return 6.9 + 20 * _log(math.sqrt((nu - 0.1) ** 2 + 1) + nu - 0.1)


def bullington(profile, h_tx, h_rx, fc_ghz):
    """Diffraction loss (dB) over a terrain profile, P.526 clause 4.5.1
    without the Earth-curvature term (paths here are < 2 km).

    profile: list of (distance from tx m, terrain height m), tx at 0, rx at
    the last distance; h_tx, h_rx: antenna heights (absolute, m). [VERIFY]"""
    if len(profile) < 3:
        return 0.0
    lam = C / (fc_ghz * 1e9)
    d = profile[-1][0]
    inner = profile[1:-1]
    s_tim = max((h - h_tx) / di for di, h in inner)          # steepest slope seen from tx
    s_tr = (h_rx - h_tx) / d
    if s_tim < s_tr:                                         # LoS path
        nu = max((h + 0 - (h_tx * (d - di) + h_rx * di) / d)
                 * math.sqrt(2 * d / (lam * di * (d - di))) for di, h in inner)
        return knife_edge_j(nu)
    s_rim = max((h - h_rx) / (d - di) for di, h in inner)    # steepest slope seen from rx
    db = (h_rx - h_tx + s_rim * d) / (s_tim + s_rim)         # Bullington point
    nu = ((h_tx + s_tim * db - (h_tx * (d - db) + h_rx * db) / d)
          * math.sqrt(2 * d / (lam * db * (d - db))))
    return knife_edge_j(nu)


# ── ITU-R P.833-10: vegetation, one terminal in woodland ─────────────────────
P833_A1, P833_ALPHA = 0.18, 0.752       # A_m = A1 f_MHz^alpha  [VERIFY]
P833_GAMMA_DB_M = 0.4                   # specific attenuation at ~3.3 GHz  [VERIFY Fig. 1]


def vegetation_loss(depth_m, fc_ghz):
    """Excess attenuation A_ev = A_m (1 - exp(-d gamma / A_m)) (dB). [VERIFY]"""
    if depth_m <= 0:
        return 0.0
    a_m = P833_A1 * (fc_ghz * 1000) ** P833_ALPHA
    return a_m * (1 - math.exp(-depth_m * P833_GAMMA_DB_M / a_m))


# ── Shadow fading: spatially correlated per link (38.901 clause 7.6.3) ───────
class Shadowing:
    """Log-normal shadowing per link, correlated over the robot's displacement
    with the scenario's decorrelation distance (exponential ACF). Seeded."""

    def __init__(self, seed=None):
        self.rng = random.Random(seed)
        self.state = {}

    def __call__(self, link, pos, sigma, d_corr):
        x, last = self.state.get(link, (None, None))
        if x is None:
            x = self.rng.gauss(0.0, 1.0)
        else:
            step = math.dist(pos[:2], last[:2])
            r = math.exp(-step / d_corr)
            x = r * x + math.sqrt(1 - r * r) * self.rng.gauss(0.0, 1.0)
        self.state[link] = (x, pos)
        return sigma * x


def scenario_pl(scenario, d2d, d3d, h_bs, h_ut, fc_ghz, los):
    f = {"RMa": pl_rma, "UMa": pl_uma, "UMi": pl_umi}[scenario]
    return f(d2d, d3d, h_bs, h_ut, fc_ghz, los)
