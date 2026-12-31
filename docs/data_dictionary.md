# Data Dictionary — Vehicle Telemetry Dataset

Author: **Manmohan**  
Course: Embedded IoT Batch 01 (`ABES_JAS26`)  
Topic: **Road Accident Risk Prediction Platform**

## Files

- `data/Vehicle Telemetry.csv` — Original 24-row, 16-column telemetry snapshot covering all four driving scenarios.
- `data/Vehicle Telemetry.xlsx` — Excel workbook copy of the original telemetry dataset.
- `data/Vehicle_Telemetry_Enriched.csv` — Formula-audited version adding the six normalised sub-scores, friction-circle utilization `U`, critical override flags, ARI formula cross-check (`max |delta| = 0.05` rounding), reduction percentages, alert reasons, and illustrative geofence coordinates anchored to `SPOTS[]` in `firmware/ari_node.ino`.

## Raw Columns (`Vehicle Telemetry.csv`)

| Column | Unit | Description |
|---|---|---|
| `S.No.` | — | Sample index (1–24) |
| `Scenario` | — | One of `Dry Urban Corridor`, `Wet Highway`, `Sharp Curve 50m`, `Low Visibility Dusk` |
| `Vehicle Speed kmh` | km/h | Fused vehicle speed (`v × 3.6`) |
| `Longitudinal Accel g` | g | Pitch-compensated forward/braking acceleration `ax` (negative = braking) |
| `Lateral Accel g` | g | Cornering acceleration `ay` |
| `Yaw Rate dps` | deg/s | Vertical-axis angular velocity `r` from MPU6050 |
| `Longitudinal Jerk m s3` | m/s³ | Time derivative of longitudinal acceleration `da/dt` |
| `Headway m` | m | Forward gap from TFmini-S LiDAR (`99` = no lead target in 12 m range) |
| `TTC s` | s | Time to collision (`99` = gap not closing or no target) |
| `Road Friction Mu` | — | Estimated tyre–road friction coefficient `μ = 0.75 − 0.45 w` |
| `Visibility Factor` | 0–1 | Normalised ambient visibility factor `ν` from LDR |
| `Calculated ARI` | 0–100 | Instantaneous Accident Risk Index computed by firmware equation |
| `EWMA Trend` | ARI pts | `T = E_f − E_s` (`λ_f = 0.30`, `λ_s = 0.05` at 20 Hz) |
| `Warning Stage` | 0–3 | `0 = OK`, `1 = ADVISORY`, `2 = CAUTION`, `3 = CRITICAL` |
| `Unassisted Baseline ARI` | 0–100 | Logged ARI with alerts muted (baseline mode) |
| `Assisted Optimized ARI` | 0–100 | Observed ARI under active staged driver warnings |

## Derived Audit Columns (`Vehicle_Telemetry_Enriched.csv`)

- `Wetness_Index_w`: `(0.75 − μ) / 0.45` clamped to `[0, 1]`
- `SSD_Ratio_R`: `d_need / d_avail`
- `Friction_Util_U`: `√(ax² + ay²) / μ`
- `S_TTC`, `S_SSD`, `S_fric`, `S_jerk`, `S_yaw`, `S_zone`: Normalised risk sub-scores `[0, 1]` matching `computeARI()` in `firmware/ari_node.ino`
- `ARI_Weighted_Sum`: `100 × (0.30 S_TTC + 0.25 S_SSD + 0.20 S_fric + 0.10 S_jerk + 0.05 S_yaw + 0.10 S_zone)`
- `Override_Triggered`: `YES` if `S_TTC ≥ 1` (`TTC ≤ 1.5 s`) or `S_fric ≥ 1` (`U ≥ 0.90`)
- `ARI_Formula_Check`: `max(ARI_Weighted_Sum, 80)` when override is active
- `Check_Delta`: `ARI_Formula_Check − Calculated ARI` (max absolute delta across all 24 rows = `0.05`)
- `Ref_Lat`, `Ref_Lon`: *Illustrative* map coordinates anchored around the two surveyed `SPOTS[]` coordinates defined in `firmware/ari_node.ino` (`28.6700, 77.4500` and `28.6820, 77.4390`), since the raw CSV does not contain GPS latitude/longitude columns.
