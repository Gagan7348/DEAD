# Agent Rules — PS168

## Architecture Lock

The following are finalized decisions. Do not re-litigate:

- **EKF** (not UKF) for state estimation
- **HMM Viterbi** (not particle filter) for map matching
- **TCN/GRU → forward velocity** as ML target (not raw position)
- **ENU** coordinate system for position
- **x-forward, y-left, z-up** body frame for NHC
- **Gravity + GNSS correlation** for mount calibration

## Safety Rules

- ML velocity estimate enters the EKF as a **measurement with uncertainty** — it never
  directly controls position.
- Never use RF jamming to simulate GNSS loss. Use physical shielding or software mask.
- Magnetometer heading is unreliable near metal — do not rely on it as primary heading
  source in mine/underground scenarios.

## Code Rules

- `timestampNanos` = nanoseconds since device boot (NOT wall-clock/UTC)
- OSM data must be bundled/pre-downloaded, never fetched live
- Ambiguous motion → represent with uncertainty, do not force hard binary decisions
- Platform = native Android (Kotlin). No Expo/React Native.
