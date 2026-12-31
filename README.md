# Road Accident Risk Prediction Platform

[![Platform](https://img.shields.io/badge/MCU-ESP32%20DevKit%20V1-blue)](#hardware-and-pin-map)
[![Telemetry](https://img.shields.io/badge/Protocol-MQTT%203.1.1-orange)](#telemetry-pipeline)
[![Dashboard](https://img.shields.io/badge/Dashboard-Interactive%20Web%20%2B%20Grafana-brightgreen)](#live-dashboard)
[![License](https://img.shields.io/badge/Course-Embedded%20IoT%20Batch%2001-lightgrey)](#author)

Real-time, vehicle-mounted ESP32 risk prediction prototype that fuses IMU, GPS, LiDAR, rain-sensor and ambient-light data into a 0–100 **Accident Risk Index (ARI)** with a dual-EWMA trend monitor, local staged alerts (OLED HUD, piezo buzzer, hazard LED strip), and an MQTT → InfluxDB → Grafana / Web live dashboard pipeline.

## Author

- **Name:** Manmohan
- **Course:** Embedded IoT Batch 01 (ABES_JAS26)

## Live Dashboard

- **Interactive Web Dashboard (GitHub Pages after publishing):** `https://manmohan05.github.io/road-accident-risk-platform/dashboard/`
- **Local Preview:** Open [`dashboard/index.html`](dashboard/index.html) directly in any modern browser (zero external dependencies; works offline and supports uploading custom `Vehicle Telemetry.csv` logs).
- **Production Stack Configs:** Import [`dashboard/grafana_dashboard.json`](dashboard/grafana_dashboard.json) into Grafana and [`dashboard/nodered_flow.json`](dashboard/nodered_flow.json) into Node-RED, with [`dashboard/mosquitto.conf`](dashboard/mosquitto.conf) for Mosquitto MQTT.

## Repository Structure

```text
road-accident-risk-platform/
├── README.md
├── firmware/
│   └── ari_node.ino                   # Complete dual-core ESP32 Arduino sketch (550 lines)
├── dashboard/
│   ├── index.html                     # Interactive offline-capable live telemetry dashboard
│   ├── grafana_dashboard.json         # Importable Grafana dashboard definition (InfluxDB/Flux)
│   ├── nodered_flow.json              # Node-RED MQTT -> InfluxDB ingestion flow
│   └── mosquitto.conf                 # Mosquitto MQTT broker config
├── data/
│   ├── Vehicle Telemetry.csv          # Original 24-row telemetry snapshot
│   ├── Vehicle Telemetry.xlsx         # Original Excel workbook
│   └── Vehicle_Telemetry_Enriched.csv # Audited CSV with all 6 sub-scores & override flags
├── docs/
│   └── data_dictionary.md             # Column definitions, formulas & notes
└── screenshots/
    ├── dashboard_overview_full.png
    ├── dashboard_critical_wet_highway.png
    ├── dashboard_sharp_curve_override.png
    ├── analytics_baseline_vs_assisted.png
    └── analytics_stage_and_environment.png
```

## Hardware and Pin Map

| Block | Component | ESP32 Pins | Purpose |
|---|---|---|---|
| MCU | ESP32 DevKit V1 | — | Core 1: sensing/ARI/alerts; Core 0: Wi-Fi/MQTT |
| IMU | MPU6050 | GPIO21 (SDA), GPIO22 (SCL) | `ax`, `ay`, `az`, yaw rate, jerk, pothole gate |
| GPS | NEO-6M | GPIO16 (RX2), GPIO17 (TX2) | Speed & blackspot geofence position |
| LiDAR | TFmini-S | GPIO26 (RX1), GPIO27 (TX1) | Forward gap `d`, closing speed, TTC |
| Rain | YL-83 | GPIO34 (ADC1) | Surface wetness index & friction `μ` estimate |
| Light | LDR + 10 kΩ | GPIO35 (ADC1) | Ambient visibility factor `ν` |
| HUD | SSD1306 OLED | GPIO21/22 (shared I²C) | Real-time speed, ARI bar, TTC, stage |
| Audio | Active buzzer | GPIO25 | Staged audible alerts |
| Visual | Relay + 12 V LED | GPIO32 (active-low) | Hazard flashing at Stage 2 & Stage 3 |

## Telemetry Pipeline

Topics published by `firmware/ari_node.ino`:

- `ari/<id>/telemetry` — 5 Hz JSON payload (speed, `ax`, `ay`, yaw, `d`, TTC, `μ`, visibility, ARI, trend, stage, flags, lat/lon)
- `ari/<id>/alert` — Immediate stage-change alert + 1 Hz repeat while Stage ≥ 2
- `ari/<id>/status` — Retained `"online"` / last-will `"offline"`

## Quick Highlights (from `data/Vehicle Telemetry.csv`)

- **Formula Audit:** All 24 telemetry rows match `computeARI()` in `ari_node.ino` within `±0.05` rounding.
- **Unassisted vs Assisted ARI (all 24 samples):** `34.09 → 24.88` (**-27.0%**)
- **Active Stage 2/3 Hazard Events (9 samples):** `66.73 → 42.18` (**-36.8%**)
- **Critical Overrides (Stage 3):** S.No. 10 (TTC = 1.4 s), S.No. 14 (TTC = 1.5 s, U = 1.39), S.No. 15 (Wet Curve U = 1.17)
- **Full-Trial KPIs (Report Section 5):** Combined tailgating & harsh-braking rate `-35.4%` (`89.6 → 57.9` per 100 km), corrective-action lead time `+1.52 s` (`0.78 s → 2.30 s`), false-alarm rate `35% → 5%`, dashboard alert latency `167 ms` mean (`246 ms` worst).

## Publishing Live on GitHub Pages

1. Create a new public GitHub repository named `road-accident-risk-platform`.
2. Push all contents of this folder to `main`.
3. In GitHub → **Settings → Pages**, select **Deploy from a branch** → `main` → `/ (root)`.
4. Your live interactive dashboard will be available at:  
   `https://manmohan05.github.io/road-accident-risk-platform/dashboard/`
