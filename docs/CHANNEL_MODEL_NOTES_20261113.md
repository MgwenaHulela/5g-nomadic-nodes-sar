# Channel model notes — 13 Nov 2026

Found while planning the fading-channel upgrade. No log was changed; this file
records how to read existing data.

## 1. Every run so far used AWGN, whatever `ch_type` says

`channel_bridge.py` computed a channel type (`TDL_D` when `los_p > 0.5`, else
`TDL_A`) and a "forgetfact" from speed, and wrote both into
`logs/channel_bridge_log.csv` as `<robot>_ch_type` and `<robot>_forgetfact`.
It only ever *sent* path loss and delay offset to OAI. The model type is fixed
at start-up (it cannot be changed by telnet in OAI 09c9bb998f), and every
channel model in `oai_configs/` is `type = "AWGN"`.

So in every run before this note:

- the radio links had **no small-scale fading** (path loss, log-normal
  shadowing and delay offset only);
- the `*_ch_type` and `*_forgetfact` columns describe a channel that was
  **never applied**. Do not quote them as the channel used.

Also, the stock rfsim never redraws a fading channel during a run
(`reGenerateChannel = false` in `radio/rfsimulator/simulator.cpp`), so even a
TDL type in the config would have been a frozen random draw, refreshed only by
telnet `modify` commands.

From commit after this note, those two columns log what is **applied**:
`AWGN` and an empty forgetfact under `SAR_CHANNEL=awgn` (the default);
`TDL_A` and the applied forgetting factor under `SAR_CHANNEL=tdl`, with the
per-link Rician factor, forgetting factor and Doppler in
`logs/channel_fading_log.csv`.

## 2. `compute_speed()` overestimated speed (fixed 13 Nov 2026)

`pose_cb()` stores the previous pose with the time of the *latest* message,
and `compute_speed()` divides the displacement between the last two pose
messages by the time since the latest one. The two intervals are unrelated,
so the result is noisy and biased upwards (the bridge printed 17.6 m/s for
robots that had just been teleported or were standing still).

It fed the correlation of the log-normal shadowing
(`rho = exp(-speed * dt / d_corr)`): higher speed, faster-changing shadowing.
So **every run before the fix had shadowing that changed faster than its
design**, most of all while robots stood still. Keep that in mind when
comparing runs from before and after the fix; never pool them silently.

Fixed by replacing it with `TickSpeed` (displacement between bridge ticks /
tick interval), which now drives both the shadowing and the Doppler.

## 3. The fading channel (SAR_CHANNEL=tdl)

- `oai_patches/rfsim_fading_regen.patch` (applied to `~/oai_sar`, only
  `librfsimulator.so` rebuilt): with `SAR_RFSIM_REGEN_US` set, rfsim redraws
  each link's fading every that many microseconds of simulated time. Unset:
  stock behaviour.
- Every link is 3GPP TDL-A with `SAR_TDL_DS_NS` delay spread (default 100 ns),
  set by command-line overrides in `restart_ran.sh` (no config file edited).
- The bridge sets, per link and at runtime:
  - `riceanf = 1/(1+K)`, `K = los_p * K_LOS`, `K_LOS = 13.3 dB` (TDL-D's
    K-factor, 3GPP TR 38.901 Table 7.7.2-4, **[VERIFY]**). OAI adds the LoS
    ray to the first tap whenever `riceanf < 1`; blocked links are Rayleigh.
  - `forgetf = J0(2*pi*fD*T)^2`: OAI blends draws as
    `sqrt(ff)*old + sqrt(1-ff)*new`, so `sqrt(ff)` is the correlation between
    redraws, and Jakes' model gives `J0(2*pi*fD*T)` for redraw interval `T`.
    `fD = (robot speed + UAV speed) * fc / c`, `fc = 3.31968 GHz`, floored
    at 1 Hz (assumption for a static link).
- A 1 ms redraw resolves Doppler up to roughly 100 Hz (combined speed of
  about 10 m/s at 3.3 GHz); faster motion would need a shorter interval.
- Known race: telnet `modify` also redraws (on the telnet thread) while rfsim
  redraws on the radio thread. Both only overwrite tap coefficients; no
  allocation is involved.

Not yet measured: the radio-thread CPU cost of TDL with 1, 2 and 4 robots,
and whether the link shows the expected fading effects (varying SINR/CQI,
MCS adaptation, HARQ retransmissions, BLER > 0).
