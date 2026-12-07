# Questions and answers for the TNSM paper (30 Nov 2026)

Ready-to-use answers for the supervisor, the cover letter and reviewers. Every fact is
traceable to `paper/journal/results/methods_reference.md`, `model_card.md` and
`journal_report.txt`. Items marked ⚠ still need an action before submission.

---

## A. Likely reviewer questions

### A1. "Why do you not compare with deep reinforcement learning or radio-map placement?"
Those methods need what a disaster site does not provide. Radio-map and site-specific
methods need a map or prior measurements of the site; deep RL needs long training in the
same environment, typically thousands of episodes, which a rescue team cannot run before
deploying. Our question is what can be done **without** site knowledge, using only what a
deployed system measures. We therefore compare against the rules an operator would actually
use without a map (centroid following, B1, and the same rule with our midhaul protection,
B2) and bound the comparison from above with a map-aware reference (the oracle), which has
the site knowledge those methods would need. The learned loop reaches 68–87 % of the
oracle's gain without a map.
⚠ Optional strengthening: one more simple terrain-blind baseline (e.g., fly towards the
robot with the worst measured uplink SNR), about 60 missions (~12 h).

### A2. "Results come only from emulation. Are they valid?"
The protocol stack is real (OAI CU/DU, Open5GS; every packet crosses the emulated air
interface and the midhaul), and only the radio channel and midhaul are modelled, with 3GPP
TR 38.901 and ITU-R models evaluated on the world geometry. We state this as a limitation.
All policies face the identical channel realisation (paired seeds), so the comparisons
between policies do not depend on the channel model being exact. Hardware validation with an
SDR-based CU/DU (Raspberry Pi 5 + USRP B210) is the next phase of the work.

### A3. "The emulator needs compensations (sync assist, watchdog, buffer cap). Do they bias the result?"
They are part of the platform, fixed before the campaign (hashed in the freeze) and applied
identically to every policy and mission, so they cannot favour one policy. They shorten
outages for all policies; their individual effect is not isolated, which we state.

### A4. "Many contrasts, no multiple-comparison correction."
Only one contrast was fixed in advance as primary: AI-Full − B2 in team readiness, per
condition. Everything else is reported as secondary and exploratory.
⚠ Action: add Holm-corrected p-values (paired sign-flip permutation test) for the primary
family. The three main effects (forest +28.0 [19.3, 38.1], hilly +25.1 [6.8, 45.8], urban
+20.3 [8.4, 31.0]) are expected to survive, but this must be computed, not assumed.

### A5. "Only 10 seeds per condition."
Each seed is a 20-min mission with four robots (about 4 700 scored robot-seconds), and seeds are
paired across policies, so between-seed variation in robot paths and shadowing cancels in the
differences. The primary effects have intervals well away from zero. E5 (antenna) uses five
seeds and is reported as exploratory.

### A6. "The model is trained on only 40 missions from the same simulator."
185 600 robot-seconds from 40 missions over five worlds. Generalisation is tested where it
matters: leave-one-terrain-out (held-out AUC 0.60–0.94, better than persistence on every
terrain) and, in the campaign, AI-LOWO on a world the model never saw (keeps 53–80 % of the
gain; established in forest and hilly terrain). The evaluation seeds were never used for
training or tuning. Field data are needed before deployment, which we state.

### A7. "Is the oracle an upper bound?"
No, and we do not call it one. It knows the site geometry and the channel model, but not
shadowing, fading or the protocol stack's state, and it optimises a heuristic objective
(robots within the UE's holding range). It is beaten by the learned loop in the damaged
condition (−9.8 pp, CI [−18.6, −2.3]). We call it a map-aware reference.

### A8. "Why does the online GP not help?"
Within a 20-min mission the GP has about 75 decisions to learn from, and its exploration bonus
adds movement (36 % of decisions move the UAV vs 19 % for AI-Offline). The offline model
already captures most of what can be predicted. We report this as a finding: a fixed model
with a measured-midhaul guard is sufficient and simpler to certify.

### A9. "Exact model configuration?"
LightGBM 4.7.0, binary, 300 trees, learning rate 0.05, 31 leaves, ≥ 50 samples per leaf,
feature fraction 0.8, no row bagging, no class weighting, no regularisation, no tuning.
Label: the robot's readiness 20 s after the sample; candidate position = where the UAV
actually was then. 19 terrain-blind features (listed in the paper and the model card).

### A10. "How exactly is AI-LOWO separated?"
By world: each held-out model is trained without any sample of the test world; the four
damaged conditions use the model trained without any urban data (streets and damaged). The
script verifies that the full-data recipe reproduces the frozen model exactly.

### A11. "Is network slicing used?"
No. All robot flows share one PDU session per UE on the default slice; C2, telemetry and
sensor flows bypass the video shaper with strict priority at the application layer, which is
not slicing. Slicing is future work.

### A12. "What are the readiness thresholds?"
Duty-ready: C2 downlink delivery ≥ 99.9 % over 10 s and p95 one-way delay ≤ 50 ms (nearest
standard: 3GPP TS 22.125 / TR 36.777 UAV C2); telemetry age ≤ 1 s; LiDAR and thermal delivery
≥ 95 %; video ≥ 0.48 Mb/s with ≥ 95 % of frames. Critical-ready (secondary): the C2 and
telemetry requirements only.

### A13. "How are confidence intervals computed?"
Percentile bootstrap of the mean paired difference: 10 000 resamples over the 10 seed-level
differences, fixed random seed. Established = interval excludes 0 and ≥ 5 pairs.

### A14. "Is the energy cost of flying considered?"
Not in the objective. We report distance flown: the learned loop flies more than the oracle
in forest (2 442 m vs 634 m per mission). Energy-aware placement is future work.
⚠ Energy per mission from the battery model is still a TODO in the paper.

---

## B. Questions you need to answer (only you / your supervisor can)

| # | Question | Notes |
|---|---|---|
| B1 | Final author list and order? ORCIDs? | SATNAC had four authors; draft has two. TNSM requires ORCID for all. |
| B2 | Critical readiness = C2 + telemetry: confirm? | Only used as a secondary metric. |
| B3 | Cover-letter disclosure of the NOMS submission (text below): approve? | Required for transparency. |
| B4 | Host machine spec for the compute-cost claim? | CPU model, cores, RAM. |
| B5 | Data repository: Zenodo under your name or UCT? Licence (e.g., CC BY 4.0)? | Needed for the DOI. |
| B6 | Add the extra simple baseline (~12 h of runs)? | Optional; strengthens A1. Check the PC hardware first. |

---

## C. Cover-letter text: disclosure of the related submission (draft)

> A related conference paper by the same authors, "Beyond Coverage: End-to-End 5G Emulation
> and Service Assurance for UAV-Assisted Multi-Robot Search and Rescue", has been submitted to
> IEEE/IFIP NOMS 2027 and is under review. It evaluates two non-learned UAV placement rules
> (hovering and centroid following) on five seeds of an earlier campaign. The present
> manuscript is self-contained and does not depend on it: it contributes a terrain-blind
> learned placement controller, a new baseline with midhaul protection, a map-aware reference,
> and a separate, pre-registered campaign of 460 missions with fresh seeds; no results, tables
> or figures are shared between the two manuscripts. The platform is described in both, in
> independent wording. We will add the citation if the conference paper is accepted.

⚠ Check the exact NOMS title and submission status before sending.

---

## D. What changed to make the paper stand-alone (30 Nov)

- No citation of, or dependence on, the NOMS paper; draft 1 kept as `main_draft1_extension.tex`.
- Platform described in full: emulated-radio mapping and calibration, sync assist, watchdog,
  buffer cap, midhaul parameters, flight, traffic, and the readiness thresholds (new Table).
- Contribution 1 is now the platform and the team metric; Table I compares with the published
  SATNAC study instead of NOMS.
- New wording throughout (no verbatim reuse of the NOMS text).
