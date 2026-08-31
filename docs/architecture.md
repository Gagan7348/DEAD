# PS168 — Technical Architecture

> Full architecture documentation — see `PS168_MASTER_PROMPT.md` §4 for the authoritative source.

## Data Flow

```
RawSensorSample (accel, gyro, mag, baro, GNSS-if-available, timestamp)
        ↓
Preprocessing (low-pass filter, bias/scale calibration, gravity separation)
        ↓
Orientation/Alignment (device-to-body-frame rotation, mount calibration)
        ↓
   ┌────┴─────┐
   ↓          ↓
ML velocity   Classical constraints
estimator     (NHC, ZARU/ZUPT)
(TCN/GRU)
   ↓          ↓
   └────┬─────┘
        ↓
EKF (fuses ML velocity + orientation + NHC/ZARU + GNSS when present)
        ↓
EKFState (position, velocity, heading, covariance/uncertainty)
        ↓
GNSS Outage State Machine (GNSS_GOOD / DEAD_RECKONING / REACQUIRED)
        ↓
Map Matcher (HMM-based Viterbi decode against reference graph)
        ↓
NavOutput (corrected position, mode, confidence)
        ↓
Android UI layer
```

## Architecture Decisions

| Decision | Choice | Rationale |
|---|---|---|
| State estimator | EKF + NHC + ZARU | Simpler, well-understood, sufficient for wheeled vehicle motion |
| Map matching | HMM (Viterbi decode) | Standard (Newson & Krumm), tractable under deadline |
| Mount calibration | Gravity + GNSS-correlation | Auto-detects phone orientation without manual setup |
| ML target | Forward velocity | Keeps ML bounded and provable (Rung 3 vs 4) |
| Coordinate system | ENU | Standard convention, no ambiguity |
| Body frame | x-forward, y-left, z-up | Consistent NHC application |

## Module Responsibilities

### engine-core/contracts/
Shared data types: `RawSensorSample`, `EKFState`, `NavOutput`, `Vec3`, `Matrix`.

### engine-core/preprocessing/
Low-pass filtering, bias/scale calibration, gravity separation from accelerometer data.

### engine-core/orientation/
Device-to-body-frame rotation matrix computation, mount calibration using gravity vector
and GNSS correlation.

### engine-core/ekf/
Extended Kalman Filter: state prediction (IMU propagation), measurement updates (ML
velocity, GNSS, NHC, ZARU/ZUPT), covariance management.

### engine-core/mapmatch/
HMM-based Viterbi map matcher. Accepts a generic graph (OSM for Continuity, trail for
Trailblaze). Same code path, different graph source.

### engine-core/outage/
GNSS outage state machine: `GNSS_GOOD → DEAD_RECKONING → REACQUIRED` with hysteresis to
prevent thrashing on flickering signals.

### ml/training/
Python scripts for training the velocity estimation model against IO-VNBD.

### ml/models/
Exported TFLite/ONNX model artifacts.

### ml/inference/
Kotlin wrapper for on-device inference at 10Hz.

### android-app/
Thin UI layer. Sensor plumbing, display, no estimation logic.
