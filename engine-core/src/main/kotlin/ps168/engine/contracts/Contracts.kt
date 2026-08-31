package ps168.engine.contracts

/**
 * GNSS fix data. Nullable in RawSensorSample — null means GNSS is unavailable.
 */
data class GnssFix(
    val latitudeDeg: Double,     // degrees, WGS84
    val longitudeDeg: Double,    // degrees, WGS84
    val altitudeM: Double?,      // meters above WGS84 ellipsoid, nullable
    val accuracyM: Float,        // estimated horizontal accuracy in meters
    val speedMps: Float?,        // m/s, nullable (not always available)
    val bearingDeg: Float?,      // degrees from true north, nullable
    val timestampNanos: Long     // nanoseconds since boot — SAME timebase as IMU.
                                  // CRITICAL: Do NOT mix with System.currentTimeMillis().
)

/**
 * Raw sensor sample — the single input type consumed by the entire pipeline.
 *
 * TIMESTAMP CONTRACT:
 *   timestampNanos is nanoseconds since device boot (from SensorEvent.timestamp
 *   on Android). This is NOT wall-clock/UTC time. Every module consuming this
 *   type must treat it as monotonic boot-time. Mixing with wall-clock anywhere
 *   will silently desynchronize modules.
 *
 * UNITS:
 *   - accel: m/s^2, device frame (includes gravity unless preprocessed)
 *   - gyro: rad/s, device frame
 *   - mag: µT (microtesla), device frame
 *   - baroPressureHpa: hectopascals
 *
 * FRAME:
 *   All sensor vectors are in DEVICE FRAME as delivered by the sensor hardware.
 *   The orientation/alignment module is responsible for rotating these into
 *   the body frame (x-forward, y-left, z-up) before they reach the EKF.
 */
data class RawSensorSample(
    val timestampNanos: Long,        // Nanoseconds since boot — NOT wall-clock.
    val accel: Vec3,                  // m/s^2, device frame
    val gyro: Vec3,                    // rad/s, device frame
    val mag: Vec3?,                     // µT, device frame. Nullable: unreliable near metal.
    val baroPressureHpa: Float?,        // Nullable: not always available
    val gnss: GnssFix?                   // Nullable: null when GNSS is unavailable
)

/**
 * Navigation mode — explicit GNSS outage state machine states.
 * Transitions are handled by the outage state machine module, not implicitly.
 */
enum class NavMode {
    /** GNSS signal is available and being fused. Normal operation. */
    GNSS_GOOD,

    /** GNSS signal lost. System is running on dead reckoning (IMU + ML + constraints). */
    DEAD_RECKONING,

    /** GNSS signal has returned after a dropout. Transitional state with extra validation
     *  to avoid thrashing on flickering signals near tunnel mouths. */
    REACQUIRED
}

/**
 * Map matching mode — which reference graph is being used for corrections.
 */
enum class MapMode {
    /** No map matching active. Default idle state. */
    NONE,

    /** Using pre-downloaded OpenStreetMap road network graph (Continuity Mode). */
    OSM,

    /** Continuity mode active but no OSM graph loaded. */
    CONTINUITY,

    /** Using self-recorded trail graph — Trailblazer Mode (no external map data). */
    TRAILBLAZE
}

/**
 * EKF output state — the fused estimate from the Extended Kalman Filter.
 *
 * COORDINATE SYSTEM: ENU (East-North-Up), meters, relative to session origin.
 * The session origin is set at the first valid GNSS fix or user-defined start point.
 *
 * BODY FRAME: x-forward, y-left, z-up — required for NHC to be applied correctly.
 */
data class EKFState(
    val positionEnu: Vec3,           // meters, East-North-Up, relative to session origin
    val velocityBody: Vec3,          // m/s, body frame (x-forward, y-left, z-up)
    val headingRad: Double,          // radians, 0 = initial heading (or true north if mag available)
    val covariance: Matrix,          // state uncertainty (covariance matrix)
    val timestampNanos: Long         // nanoseconds since boot — same timebase as RawSensorSample
)

/**
 * Final navigation output — the pipeline's end product, consumed by the UI layer.
 *
 * This is the ONLY type the Android app should consume. It contains:
 * - Corrected position (after map matching, if applicable)
 * - Current navigation mode (GNSS status)
 * - Confidence level (derived from EKF covariance)
 * - Active map mode (Continuity vs Trailblaze)
 * - Heading, distance, and navigation guidance for UI display
 */
data class NavOutput(
    val positionEnu: Vec3,           // meters, ENU, relative to session origin
    val mode: NavMode,                // GNSS_GOOD | DEAD_RECKONING | REACQUIRED
    val confidence: Float,             // 0.0 (no confidence) to 1.0 (full confidence)
    val activeMapMode: MapMode,        // NONE | OSM | CONTINUITY | TRAILBLAZE
    val headingDeg: Double = 0.0,      // degrees, 0 = North, clockwise
    val distanceTraveledM: Double = 0.0, // cumulative distance traveled in meters
    val trailblazeState: String = "IDLE", // IDLE | RECORDING | RETRACING
    val trailNodeCount: Int = 0,       // number of trail nodes recorded so far
    val navBearingDeg: Double? = null,  // bearing to next waypoint during retrace (degrees)
    val navDistanceM: Double? = null,   // distance to next waypoint during retrace (meters)
    val navDirectionText: String? = null // human-readable nav guidance e.g. "HEAD NE, 25m"
)
