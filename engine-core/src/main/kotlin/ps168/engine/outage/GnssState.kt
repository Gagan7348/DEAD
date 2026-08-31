package ps168.engine.outage

/**
 * Defines the current state of the GNSS (GPS) signal reliability.
 */
enum class GnssState {
    /**
     * GNSS is reliable. The EKF trusts GNSS measurements.
     */
    GNSS_GOOD,
    
    /**
     * GNSS is lost or degraded (e.g. tunnel, urban canyon). 
     * The EKF relies entirely on Dead Reckoning (IMU + ML Velocity + Constraints).
     */
    DEAD_RECKONING,
    
    /**
     * GNSS has just returned after an outage and has been stable for N consecutive samples.
     * The EKF will begin smoothly converging its drifted DR state back to the true GNSS state.
     */
    REACQUIRED
}
