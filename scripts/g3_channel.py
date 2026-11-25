"""Per-link large-scale channel for the 3GPP worlds: world geometry
(world_geom.py) decides LoS, blockage, indoor, terrain and canopy; the
standards (channel3gpp.py) turn that into loss. Used by channel_bridge.py
when SAR_WORLD = sar_g3_*.

  scenario   rural / hilly / forest -> RMa;  urban -> UMa while the UAV is
             above the 90th-percentile rooftop height, else UMi street canyon
  LoS        no building on the ray (the robot's own building excepted)
  NLoS       scenario NLoS formula (max(LoS, NLoS'), per 38.901)
  terrain    RMa LoS formula + ITU-R P.526 Bullington diffraction over the
             profile (hilly); a terrain-blocked link counts as NLoS for fading
  indoor     38.901 O2I: base PL to the outer wall + PL_tw + 0.5 d_in, with
             d_in MEASURED along the ray; damaged / collapsed buildings add
             SAR_RUBBLE_DB (swept, row 4) on top of the LOW-loss wall model
             (SAR_COLLAPSED_O2I; 15 Nov: a collapsed shell is open, and with the
             high-loss model every indoor robot was out of reach at 0 dB rubble)
  canopy     ITU-R P.833 excess loss for the ray's length inside tree crowns
  shadowing  log-normal, correlated over the robot's displacement with the
             scenario's decorrelation distance (seeded)

Returns PL (dB), a LoS flag for fast fading, the scenario K-factor and a
breakdown that the bridge logs (logs/g3_channel_log.csv).
"""
import math
import os

import channel3gpp as c3
from world_geom import WorldGeom

FC_GHZ = 3.31968
UE_ANT_M = float(os.environ.get("SAR_UE_ANT_M", "0.3"))   # robot antenna above ground (E5 sweep, 23 Nov)
RUBBLE_DB = float(os.environ.get("SAR_RUBBLE_DB", "0"))     # extra loss in damaged buildings (swept)
COLLAPSED_STATES = ("damaged", "collapsed")
COLLAPSED_O2I = os.environ.get("SAR_COLLAPSED_O2I", "low")       # "low" (v3, 15 Nov 22:00) | "high"


class G3Channel:
    def __init__(self, world, seed=None):
        self.geom = WorldGeom(world)
        self.kind = self.geom.meta["scenario"]          # RMa | urban
        self.shadow = c3.Shadowing(seed)
        print(f"[g3] {world}: UE antenna {UE_ANT_M} m, rubble {RUBBLE_DB} dB, collapsed O2I {COLLAPSED_O2I}",
              flush=True)

    def scenario(self, uav):
        if self.kind != "urban":
            return "RMa"
        return "UMa" if uav[2] - self.geom.ground(uav[0], uav[1]) > self.geom.rooftop_m else "UMi"

    def link(self, name, uav, ue):
        ue_ant = (ue[0], ue[1], ue[2] + UE_ANT_M)
        g = self.geom.link(uav, ue_ant)
        sc = self.scenario(uav)
        h_bs = max(uav[2] - self.geom.ground(uav[0], uav[1]), 1.0)
        h_ut = 1.5                                          # 38.901 UT height convention
        d2d = math.dist(uav[:2], ue_ant[:2])
        d3d = math.dist(uav, ue_ant)
        los = not g["blockers"]
        pl, sig = c3.scenario_pl(sc, d2d, d3d, h_bs, h_ut, FC_GHZ, los)
        parts = {"scenario": sc, "base_db": round(pl, 2), "blockers": len(g["blockers"])}
        diff = 0.0
        if g["profile"] is not None:
            diff = c3.bullington(g["profile"], uav[2], ue_ant[2], FC_GHZ)
            if diff > 6.0:                                  # beyond grazing: terrain-shadowed
                los = False
            pl += diff
        parts["diffraction_db"] = round(diff, 2)
        o2i = 0.0
        if g["indoor"] is not None:
            model = COLLAPSED_O2I if g["indoor"]["state"] in COLLAPSED_STATES else g["indoor"]["o2i"]
            o2i, sig_p = c3.o2i_loss(FC_GHZ, g["indoor"]["d_in_m"], model)
            if g["indoor"]["state"] in COLLAPSED_STATES:
                o2i += RUBBLE_DB
            sig = math.hypot(sig, sig_p)
            los = False
            pl += o2i
        parts["o2i_db"] = round(o2i, 2)
        veg = c3.vegetation_loss(g["canopy_m"], FC_GHZ)
        pl += veg
        parts["canopy_m"] = round(g["canopy_m"], 1)
        parts["vegetation_db"] = round(veg, 2)
        if veg > 10.0:
            los = False
        sf = self.shadow(name, ue, sig, c3.SF_DCORR_M[(sc, los)])
        pl += sf
        parts["shadow_db"] = round(sf, 2)
        parts["los"] = int(los)
        return pl, los, c3.K_DB[sc], d3d, parts

    def midhaul_excess_db(self, uav, gs, f_ghz, wall_db=20.0):
        """Excess over free space for the UAV -> ground-station radio (5.8 GHz):
        terrain diffraction (P.526), vegetation (P.833) and WALL_DB per
        building crossed [VERIFY: assumption for a PtP link through a building]."""
        g = self.geom.link(uav, gs)
        ex = 0.0
        if g["profile"] is not None:
            ex += c3.bullington(g["profile"], uav[2], gs[2], f_ghz)
        ex += wall_db * len(g["blockers"])
        ex += c3.vegetation_loss(g["canopy_m"], f_ghz)
        return ex
