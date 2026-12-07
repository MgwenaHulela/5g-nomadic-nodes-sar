# TNSM draft 3: check report (1 Dec 2026)

## Numbers
- Every table is generated from the j1 result files by `scripts/mission/journal_tables_v3.py`;
  figures by `scripts/mission/journal_figs_v3.py`; Holm test by `scripts/mission/journal_holm.py`.
- Text numbers cross-checked against `journal_contrasts.csv`, `journal_holm_primary.csv`,
  `journal_per_run.csv` (460 valid runs) and `model_card.md`. Matches the external draft's values.

## References (43 cited)
- Journal/conference entries checked against OpenAlex (title, volume, pages, DOI); arXiv-only entries
  checked against arXiv. Fixed on 1 Dec: Zhang 2021 (pages), Zhao 2021 (full authors, pages),
  Spantideas 2025 (authors, vol 22(2) 1108-1128), AERPAW (Commun. Mag. 63(2) 78-84, DOI),
  Lyu 2024 (vol 23(7) 7712-7727), Groshev 2025 (vol 22(4) 3046-3059), Khan 2024 (pages),
  OAI/Nikaein author list confirmed. No [VERIFY] remains on any cited entry.
- Standards (3GPP/ITU/IEEE) are cited by document number; 3GPP TS 38.401 has no version/year
  (BibTeX warning only) - add the release you used if you want one.

## Still for you
1. Author names, affiliations, ORCIDs, funding (red TODO, title block).
2. Data availability: Zenodo DOI (red TODO).
3. Author biographies and photos (red TODO).
4. Length: 11 pages incl. references (Fig. 7 was folded into Table IX). Check the TNSM
   free-page allowance; the next easiest cut is Table VII (KPI table).
5. Cover letter: disclose the related NOMS 2027 submission (text in tnsm/QA_answers.md, section C).

## Claims a reviewer may probe (already stated honestly in the text)
- Only forest survives Holm; urban/hilly are large but not confirmatory (10 seeds).
- Emulated channel, emulator compensations (sync assist, watchdog, buffer cap) not isolated.
- Antenna height affects geometry only; 38.901 at its 1.5 m convention.
- Oracle is a reference, not an upper bound; its interface faults and reruns are disclosed.
- Distance is not energy; no slicing.

## Draft 4 (2 Dec 2026): B0 hover baseline added (block A3)
- 80 B0 runs (8 conditions x 10 j1 seeds) on stacks s1+s2, 1 Dec 22:40 to 2 Dec 14:51; freeze check OK before every run; queue built by scripts/mission/make_queue_b0.py (no frozen file changed).
- 1 run (rural s2) had a PX4 start failure: logs moved to logs/stacks/s2/excluded_px4fail_20261202/, rerun with the same seed: OK. 540/540 runs valid.
- Primary family (AI-Full - B2) unchanged. New supplementary Holm family AI-Full - B0 (journal_holm.py, family supp_vs_B0): Holm-significant in rural, urban, forest (0.016) and D20 (0.049); hilly/D0/D10/D30 0.070-0.088. All 8 bootstrap CIs exclude 0.
- B2 - B0 in hilly: -18.0 pp [-39.5, 0.8] (not established); B1 - B0: -18.8 [-39.6, -0.4] (established).
- New: Table VII (\BzeroRows), Sec. "Does moving the cell help?", B0 in readiness.pdf and rubble.pdf (violet, slot 7), abstract/method/campaign table/conclusion updated to 540 missions.
- Paper is now 12 pages (was 11). Backups of the pre-B0 state: paper/journal/results.bak_20261202_preB0, paper/journal/tnsm_v3.bak_20261202_preB0, scripts/mission/.*.bak_20261202_preB0.

- 7 Dec 2026: a comment line in scripts/midhaul_shaper.py (a frozen file) was edited after the campaign; behaviour is unchanged, but its SHA-256 no longer matches FREEZE.json. The exact frozen file set, verified against FREEZE.json (69/69), is archived in backups/git_prerewrite_20261207/frozen_files_j1.tar.gz for the data deposit.
