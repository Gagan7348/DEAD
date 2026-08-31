package ps168.engine.preprocessing

import ps168.engine.contracts.Vec3

/**
 * Applies a simple low-pass filter (Exponential Moving Average) to sensor signals
 * to remove high-frequency noise.
 * 
 * y_i = alpha * x_i + (1 - alpha) * y_{i-1}
 */
class LowPassFilter(private val alpha: Double) {
    private var lastValue: Vec3? = null

    fun filter(current: Vec3): Vec3 {
        val prev = lastValue
        if (prev == null) {
            lastValue = current
            return current
        }
        val filtered = (current * alpha) + (prev * (1.0 - alpha))
        lastValue = filtered
        return filtered
    }
    
    fun reset() {
        lastValue = null
    }
}

/**
 * IMU Preprocessor — handles bias removal and filtering (Rung 2).
 */
class ImuPreprocessor(
    accelAlpha: Double = 0.2, // Smoother for accel (noisy)
    gyroAlpha: Double = 0.5   // Faster response for gyro
) {
    private val accelFilter = LowPassFilter(accelAlpha)
    private val gyroFilter = LowPassFilter(gyroAlpha)

    // Calibration biases (determined from stationary periods)
    var accelBias = Vec3.ZERO
    var gyroBias = Vec3.ZERO

    fun processAccel(rawAccel: Vec3): Vec3 {
        // Subtract bias, then filter
        val unbiased = rawAccel - accelBias
        return accelFilter.filter(unbiased)
    }

    fun processGyro(rawGyro: Vec3): Vec3 {
        // Subtract bias, then filter
        val unbiased = rawGyro - gyroBias
        return gyroFilter.filter(unbiased)
    }
}
