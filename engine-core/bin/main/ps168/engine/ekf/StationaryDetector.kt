package ps168.engine.ekf

import ps168.engine.contracts.Vec3

/**
 * Detects if the vehicle is stationary by examining the variance/magnitude
 * of the raw accelerometer over a short window.
 */
class StationaryDetector(
    private val windowSize: Int = 10,
    private val varianceThreshold: Double = 0.05
) {
    private val accelWindow = ArrayDeque<Vec3>()

    /**
     * @param rawAccel The raw accelerometer reading (with gravity, before filtering)
     * @return true if the vehicle is deemed stationary
     */
    fun isStationary(rawAccel: Vec3): Boolean {
        if (accelWindow.size >= windowSize) {
            accelWindow.removeFirst()
        }
        accelWindow.addLast(rawAccel)

        if (accelWindow.size < windowSize) {
            return true // Assume stationary at boot
        }

        // Calculate variance of magnitude
        var meanMag = 0.0
        val mags = DoubleArray(windowSize)
        
        for ((i, vec) in accelWindow.withIndex()) {
            val mag = vec.norm()
            mags[i] = mag
            meanMag += mag
        }
        meanMag /= windowSize

        var variance = 0.0
        for (mag in mags) {
            variance += (mag - meanMag) * (mag - meanMag)
        }
        variance /= windowSize

        return variance < varianceThreshold
    }
}
