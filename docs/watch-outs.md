# PS168 — Watch-Outs

Critical pitfalls and constraints that every team member must be aware of.

## Timestamp Handling (CRITICAL)

`SensorEvent.timestamp` is **nanoseconds since device boot**, NOT wall-clock/UTC time.
Every module that consumes `RawSensorSample.timestampNanos` must treat it as such.
Mixing it with `System.currentTimeMillis()` anywhere will **silently desynchronize
modules** with no obvious error.

## RF Jamming — DO NOT USE

**Never use RF jamming to simulate GNSS loss**, even briefly. Actively jamming a
safety-of-life RF service is illegal in every relevant jurisdiction. Instead:
- Use **physical shielding** (Faraday pouch/aluminum foil around the phone)
- Use a **software GNSS-input mask** (ignore GNSS readings in code)

State this explicitly if presenting — it reads as credibility, not a limitation.

## Magnetometer Reliability

Magnetometer heading is **unreliable near metal and machinery** (underground, mines,
vehicles with strong metal frames). Do not rely on it as a primary heading source in
these environments. Gyro-integrated relative heading is more robust, even though it
drifts without an external reference.

## OSM Data Must Be Bundled

Continuity Mode's OSM data must be a **pre-downloaded regional extract bundled with the
app**, not fetched live. There is no internet connectivity exactly when Continuity Mode's
GNSS-loss scenario occurs (tunnels, underground), by definition.

## ML Output Must Not Bypass EKF

The ML velocity estimate enters the EKF as a **measurement with its own uncertainty**.
It must never directly control position output. This is the entire safety/provability
architecture — if ML is wrong, the EKF's physics constraints (NHC/ZARU) prevent garbage
position output.

## Ambiguous Motion

Do not force a hard turn/no-turn decision on ambiguous, low-confidence motion signals.
Represent uncertainty honestly. A gradual curve that is neither clearly "turn" nor
"straight" should be reflected in the covariance, not forced into a binary.

## NHC Assumes Wheeled Motion

Non-Holonomic Constraints assume a vehicle cannot slip sideways. This is valid for
wheeled vehicles on roads. It is **NOT valid for pedestrian gait**. Do not apply NHC
to pedestrian walking — it will fight the estimate.

## Trailblaze Honest Claims

A trailblazed path is reliable for **retracing your own route**. It is NOT survey-grade
absolute positioning with zero GNSS reference. Always state the first claim, never
the second.
