package ps168.engine.outage

/**
 * Manages transitions between GNSS_GOOD, DEAD_RECKONING, and REACQUIRED states.
 * Uses hysteresis to prevent rapid thrashing on flickering signals.
 */
class GnssStateMachine(
    private val accuracyThresholdMeters: Double = 20.0,
    private val timeoutNanos: Long = 3_000_000_000L, // 3 seconds
    private val requiredConsecutiveGoodFixes: Int = 3
) {
    var currentState: GnssState = GnssState.GNSS_GOOD
        private set
        
    private var lastGoodGnssTimeNanos: Long = 0L
    private var consecutiveGoodFixes: Int = 0

    /**
     * Called at every time step (e.g. 10Hz) to update the state machine.
     * 
     * @param currentTimeNanos The current engine time.
     * @param gnssAccuracyMeters The reported GNSS accuracy if a fix was received this tick, or null if no fix.
     */
    fun update(currentTimeNanos: Long, gnssAccuracyMeters: Double?) {
        val isFixGood = gnssAccuracyMeters != null && gnssAccuracyMeters <= accuracyThresholdMeters
        val timeSinceLastGoodFix = currentTimeNanos - lastGoodGnssTimeNanos

        if (isFixGood) {
            consecutiveGoodFixes++
            lastGoodGnssTimeNanos = currentTimeNanos
        } else {
            consecutiveGoodFixes = 0
        }

        when (currentState) {
            GnssState.GNSS_GOOD -> {
                if (timeSinceLastGoodFix > timeoutNanos) {
                    // We've lost GNSS for too long
                    currentState = GnssState.DEAD_RECKONING
                }
            }
            GnssState.DEAD_RECKONING -> {
                if (consecutiveGoodFixes >= requiredConsecutiveGoodFixes) {
                    // Hysteresis met: signal is stable again
                    currentState = GnssState.REACQUIRED
                }
            }
            GnssState.REACQUIRED -> {
                // Instantly transition back to good once reacquired
                // (In a more advanced system, REACQUIRED might last for a few seconds to slowly blend the EKF state)
                currentState = GnssState.GNSS_GOOD
            }
        }
    }
}
