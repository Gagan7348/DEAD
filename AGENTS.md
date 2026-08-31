# PS168 — Agent Instructions

**Every session, before writing code, read:**
1. This file
2. `docs/PS168_MASTER_PROMPT.md` — the single source of truth for architecture and reasoning
3. Everything in `.agents/rules/`

## Key Constraints

- **Architecture decisions in §4.2 of the Master Prompt are final.** Do not re-derive or
  second-guess them — implement as stated.
- **Repo skeleton in §8 is fixed.** Do not invent an alternative module structure.
- **Data contracts in §4.3 are fixed.** Any module consuming or producing
  `RawSensorSample`, `EKFState`, or `NavOutput` must conform exactly, including field
  names and units.
- **Follow the build order in §12.** Do not begin EKF work before the sensor/data schemas
  and IO-VNBD loader are in place.
- **When uncertain about scope**, default to the Floor tier in §10 first.
- **Platform is native Android (Kotlin).** Do not introduce Expo/React Native into
  `android-app/` under any circumstance.
- **`SensorEvent.timestamp` is nanoseconds since boot**, NOT wall-clock/UTC. Every module
  must treat `timestampNanos` as such.

## Build Order (§12)

1. Repo/docs/module scaffolding ← **START HERE**
2. Sensor/data schemas (contracts locked)
3. IO-VNBD loader
4. Naive DR baseline (Rung 1) ← **Priority Zero / screening submission**
5. Preprocessing/orientation (Rung 2)
6. EKF + NHC/ZARU (Rung 3)
7. ML velocity model (Rung 4)
8. Rung 3 vs Rung 4 evaluation + plots
9. GNSS outage state machine
10. Map matching (HMM/Viterbi, Continuity Mode)
11. Trailblaze mode
12. Android integration
13. Hardening + multi-device validation

## Scope Tiers (§10)

| Tier | Deliverables |
|---|---|
| **Floor** | Rung 1-3 baseline, basic EKF, Trailblaze return-to-start arrow |
| **Target** | Rung 4 (ML velocity), GNSS outage state machine, Continuity Mode map matching |
| **Stretch** | Trailblaze second-pass trail matching, multi-device validation |
