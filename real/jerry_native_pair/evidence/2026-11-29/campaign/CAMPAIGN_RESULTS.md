# Native v5 recorded test inventory

All available attempts are retained. Times use host NAVIGATE→ARRIVE events. Completion does not independently establish no contact. See ../reported_observations/ for prior operator reports.

| Cohort | Mode | Attempts | Completed | Expected stale landings | Other incomplete | Completed mean (s) |
|---|---|---:|---:|---:|---:|---:|
| clean_v5 | off | 3 | 3 | 0 | 0 | 64.055 |
| clean_v5 | on | 4 | 3 | 0 | 1 | 65.126 |
| fan_v5 | off | 2 | 2 | 0 | 0 | 71.987 |
| fan_v5 | on | 3 | 2 | 0 | 1 | 76.760 |
| freeze_v5 | on | 3 | 0 | 3 | 0 | — |
| exploratory_v5 | on | 1 | 1 | 0 | 0 | 63.897 |

| Run (UTC) | Cohort | Outcome | Nav time (s) |
|---|---|---|---:|
| 20261129T201715Z_wedgebug_native_clear_on | historical | mission_completed | 9.470 |
| 20261129T201759Z_wedgebug_native_off_r1 | historical | mission_completed | 67.633 |
| 20261129T202030Z_wedgebug_native_on_r1 | historical | incomplete_or_error | — |
| 20261129T202433Z_wedgebug_native_on_r1 | historical | incomplete_or_error | — |
| 20261129T203704Z_wedgebug_native_clear_on | historical | mission_completed | 4.807 |
| 20261129T203754Z_wedgebug_native_on_r1 | historical | incomplete_or_error | — |
| 20261129T205025Z_wedgebug_native_on_r1 | historical | incomplete_or_error | — |
| 20261129T205807Z_wedgebug_native_on_r1 | historical | incomplete_or_error | — |
| 20261129T211806Z_wedgebug_native_on_r1 | exploratory_v5 | mission_completed | 63.897 |
| 20261129T212644Z_wedgebug_native_off_r1 | clean_v5 | mission_completed | 60.567 |
| 20261129T212826Z_wedgebug_native_on_r1 | clean_v5 | mission_completed | 60.341 |
| 20261129T213153Z_wedgebug_native_on_r2 | clean_v5 | mission_completed | 56.638 |
| 20261129T213331Z_wedgebug_native_off_r2 | clean_v5 | mission_completed | 62.422 |
| 20261129T214535Z_wedgebug_native_on_r3 | clean_v5 | incomplete_or_error | — |
| 20261129T214608Z_wedgebug_native_on_r3 | clean_v5 | mission_completed | 78.400 |
| 20261129T214813Z_wedgebug_native_off_r3 | clean_v5 | mission_completed | 69.176 |
| 20261129T221433Z_wedgebug_native_freeze_on_r1 | freeze_v5 | expected_stale_landing | — |
| 20261129T221521Z_wedgebug_native_freeze_on_r2 | freeze_v5 | expected_stale_landing | — |
| 20261129T221604Z_wedgebug_native_freeze_on_r3 | freeze_v5 | expected_stale_landing | — |
| 20261129T222912Z_wedgebug_native_fan_off_r1 | fan_v5 | mission_completed | 70.941 |
| 20261129T223743Z_wedgebug_native_fan_on_r1 | fan_v5 | boundary_landing | — |
| 20261129T223843Z_wedgebug_native_fan_on_r1 | fan_v5 | mission_completed | 57.937 |
| 20261129T225020Z_wedgebug_native_fan_off_r2 | fan_v5 | mission_completed | 73.033 |
| 20261129T225839Z_wedgebug_native_fan_on_r2 | fan_v5 | mission_completed | 95.582 |

## Interpretation

- Clean: three completed runs per mode, plus one ON startup-acknowledgement error. The console of that error mentions TAKEOFF; do not call it a confirmed ground-only failure.
- Fan: two completed runs per mode plus one ON boundary landing during SETTLE, before navigation. OFF collision / ON success contrast was not observed.
- Freeze: three reason17 landings with stale reason3 and recorded age≈0.36s; expected protective behavior, not mission completion.
- Fan setting is qualitative (rear_low_fixed), not measured airspeed or a certified disturbance bound.
- Historical firmware versions and the exploratory first v5 ON are separate from the three-round clean comparison.
