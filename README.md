# PS168 — Intelligent Dead Reckoning Navigation Engine

> AI/ML-based Intelligent Dead Reckoning system for seamless navigation — ISRO SIH26168

## Overview

A reusable navigation engine that fuses smartphone IMU + GNSS to provide continuous
positioning during GNSS blackout (tunnels, underground parking, urban canyons, forest
cover). Built for SIH 2026, Problem Statement SIH26168.

## Two Operating Modes

- **Continuity Mode** — Map-matched dead reckoning using pre-downloaded OpenStreetMap
  data during GNSS dropout. The core PS deliverable.
- **Trailblaze Mode** — Infrastructure-free return navigation for genuinely unmapped
  areas (mines, off-road). Records its own trail graph instead of using OSM.

## Architecture

```
IMU → Preprocessing → ML Velocity Estimator ─┐
                                               ├→ EKF → Map Matcher → NavOutput
             Classical Constraints (NHC/ZARU) ─┘
```

See `docs/architecture.md` for the full technical architecture.

## Dataset

- **IO-VNBD** — [github.com/onyekpeu/IO-VNBD](https://github.com/onyekpeu/IO-VNBD)
- Paper: [arXiv:2005.01701](https://arxiv.org/abs/2005.01701)

## Project Structure

```
ps168-dr-engine/
├── engine-core/       # Platform-agnostic estimation logic (Kotlin)
├── ml/                # ML pipeline (Python training, Kotlin inference)
├── data/              # Dataset loaders + IO-VNBD data
├── evaluation/        # Baseline ladder (Rung 1-6) + plots
├── android-app/       # Native Android UI layer (Kotlin)
└── docs/              # Architecture, master prompt, watch-outs
```

## Baseline Ladder

| Rung | System | Purpose |
|---|---|---|
| 1 | Raw IMU double-integration | Worst-case baseline |
| 2 | + Preprocessing | Preprocessing contribution |
| 3 | + EKF + NHC/ZARU | Physics-only ceiling |
| 4 | + Learned velocity (ML) | **AI contribution quantified** |
| 5 | + GNSS outage + map matching | Full Continuity Mode |
| 6 | + Trailblaze mode | Full system |

## Team

SIH 2026 — 6 members | Deadline: September 20, 2026

## License

TBD
