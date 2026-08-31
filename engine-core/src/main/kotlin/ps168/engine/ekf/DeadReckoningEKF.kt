package ps168.engine.ekf

import ps168.engine.contracts.EKFState
import ps168.engine.contracts.Matrix
import ps168.engine.contracts.Vec3
import kotlin.math.cos
import kotlin.math.sin

/**
 * Basic Extended Kalman Filter for Dead Reckoning (Rung 3).
 *
 * State: 
 * - Position (x, y, z) in ENU frame
 * - Velocity (vx, vy, vz) in Body frame
 * - Heading (yaw) in radians
 * 
 * Note: A full EKF would track a 15-state vector (including biases). 
 * For this baseline Rung 3 implementation, we track a reduced state (7-state) 
 * assuming biases are removed in preprocessing.
 */
class DeadReckoningEKF {
    
    var position = Vec3.ZERO
    var velocity = Vec3.ZERO
    var heading: Double = 0.0
    var covariance = Matrix.identity(7) // 7x7 covariance matrix
    
    var lastTimestampNanos: Long = 0

    // GNSS velocity derivation state
    private var lastGnssEast: Double? = null
    private var lastGnssNorth: Double? = null
    private var lastGnssTimestampNanos: Long = 0L

    fun initialize(startPos: Vec3, startHeading: Double, timestampNanos: Long) {
        position = startPos
        heading = startHeading
        velocity = Vec3.ZERO
        lastTimestampNanos = timestampNanos
        covariance = Matrix.identity(7) // Reset uncertainty
        lastGnssEast = null
        lastGnssNorth = null
        lastGnssTimestampNanos = 0L
    }

    /**
     * Prediction step: integrate IMU (accelerometer and gyroscope).
     * @param accelBody Accelerometer in body frame (m/s^2), gravity removed.
     * @param gyroBody Gyroscope in body frame (rad/s).
     */
    fun predict(accelBody: Vec3, gyroBody: Vec3, timestampNanos: Long) {
        if (lastTimestampNanos == 0L) {
            lastTimestampNanos = timestampNanos
            return
        }

        val dt = (timestampNanos - lastTimestampNanos) / 1_000_000_000.0
        if (dt <= 0) return
        
        // Hardening: If time gap is too large (e.g. app was paused), skip prediction 
        // to prevent massive state jumps.
        if (dt > 1.0) {
            lastTimestampNanos = timestampNanos
            return
        }

        // 1. Update Heading (Yaw) from Gyro Z
        heading += gyroBody.z * dt
        
        // 2. Update Velocity in body frame + apply 50 m/s safety bound
        velocity += accelBody * dt
        velocity = Vec3(
            velocity.x.coerceIn(-50.0, 50.0),
            velocity.y.coerceIn(-50.0, 50.0),
            velocity.z.coerceIn(-50.0, 50.0)
        )

        // 3. Update Position in ENU (Navigation) frame
        // Rotate body velocity to ENU using heading
        val vEast = velocity.x * cos(heading) - velocity.y * sin(heading)
        val vNorth = velocity.x * sin(heading) + velocity.y * cos(heading)
        val vUp = velocity.z // Simple assumption: Z_body ~ Up

        position += Vec3(vEast * dt, vNorth * dt, vUp * dt)
        
        // 4. Update Covariance (Simplified: just grow uncertainty over time)
        // A full EKF computes F = I + Jacobian * dt and P = F*P*F^T + Q
        // For Rung 3 baseline, we approximate process noise growth.
        for (i in 0 until 7) {
            covariance[i, i] = (covariance[i, i] + 0.01 * dt).coerceAtMost(1000.0)
        }

        lastTimestampNanos = timestampNanos
    }

    /**
     * Non-Holonomic Constraints (NHC).
     * Assumes a wheeled vehicle cannot slide sideways (vy ≈ 0) or jump (vz ≈ 0).
     */
    fun applyNHC() {
        // Pseudo-measurement update: vy = 0, vz = 0
        // We gently pull lateral and vertical velocity to zero to prevent unbounded drift.
        velocity = Vec3(
            velocity.x.coerceIn(-50.0, 50.0),
            velocity.y * 0.1,
            velocity.z * 0.1
        )
        
        // Reduce covariance for vy and vz
        covariance[4, 4] = covariance[4, 4] * 0.5 // vy variance
        covariance[5, 5] = covariance[5, 5] * 0.5 // vz variance
    }

    /**
     * Zero Velocity Update (ZUPT) and Zero Angular Rate Update (ZARU).
     * Applied when the vehicle is stationary.
     */
    fun applyStationaryConstraints() {
        velocity = Vec3.ZERO
        
        // Reduce covariance drastically for velocity
        covariance[3, 3] = 1e-4 // vx
        covariance[4, 4] = 1e-4 // vy
        covariance[5, 5] = 1e-4 // vz
    }
    
    /**
     * Rung 4: Machine Learning Velocity Measurement Update.
     * @param mlSpeed The speed estimated by the Neural Network.
     */
    fun applyMlVelocityMeasurement(mlSpeed: Double) {
        // Simple measurement update: trust the ML speed for forward velocity (vx)
        // A full EKF would calculate the Kalman Gain based on measurement noise R and state covariance P.
        // For this baseline, we do a direct blending (e.g. 90% ML, 10% IMU integrated)
        
        val mlVx = mlSpeed.coerceIn(0.0, 50.0)
        
        // Innovation
        val innovation = mlVx - velocity.x
        
        // Kalman Gain approximation
        val kGain = 0.9 // High trust in ML over double integration
        val newVx = (velocity.x + kGain * innovation).coerceIn(-50.0, 50.0)
        
        velocity = Vec3(newVx, velocity.y, velocity.z)
        
        // Reduce covariance for vx since we just measured it
        covariance[3, 3] = covariance[3, 3] * (1.0 - kGain)
    }

    /**
     * GNSS Measurement Update (Phase 3).
     * Derives velocity from consecutive GNSS position fixes and blends with IMU velocity,
     * gently decays vertical velocity, and enforces 50 m/s safety bounds.
     *
     * @param gnssEast Easting in meters
     * @param gnssNorth Northing in meters
     * @param accuracy GNSS reported accuracy in meters
     * @param timestampNanos Timestamp of the GNSS fix
     */
    fun applyGnssMeasurement(gnssEast: Double, gnssNorth: Double, accuracy: Double, timestampNanos: Long = lastTimestampNanos) {
        // 1. Position Innovation (Measurement - Prediction)
        val innovX = gnssEast - position.x
        val innovY = gnssNorth - position.y
        
        // Kalman Gain approximation
        val kGain = if (accuracy < 5.0) 0.8 else if (accuracy < 15.0) 0.5 else 0.2
        
        position = Vec3(
            position.x + kGain * innovX,
            position.y + kGain * innovY,
            position.z * 0.9 // Gentle vertical decay to prevent 2D drift
        )
        
        // Reduce position covariance
        covariance[0, 0] = covariance[0, 0] * (1.0 - kGain)
        covariance[1, 1] = covariance[1, 1] * (1.0 - kGain)

        // 2. Derive velocity from consecutive GNSS position fixes
        if (lastGnssEast != null && lastGnssNorth != null && lastGnssTimestampNanos > 0L) {
            val dtGnss = (timestampNanos - lastGnssTimestampNanos) / 1_000_000_000.0
            
            // If there was an outage (> 5 seconds), reset last GNSS anchor
            if (dtGnss > 5.0) {
                lastGnssEast = gnssEast
                lastGnssNorth = gnssNorth
                lastGnssTimestampNanos = timestampNanos
                return
            }

            val dEast = gnssEast - lastGnssEast!!
            val dNorth = gnssNorth - lastGnssNorth!!
            val dist = kotlin.math.sqrt(dEast * dEast + dNorth * dNorth)

            // Only update velocity when a new distinct GPS fix is received (dist > 0.05m and dt >= 0.2s)
            if (dist > 0.05 && dtGnss >= 0.2) {
                val gnssSpeed = dist / dtGnss
                
                // Blend derived GNSS speed with IMU body forward velocity (vx)
                val velBlend = if (accuracy < 5.0) 0.8 else if (accuracy < 15.0) 0.5 else 0.2
                val newVx = velocity.x + velBlend * (gnssSpeed - velocity.x)
                
                // Vertical and lateral velocity gently decay each GNSS update
                val newVy = velocity.y * 0.5
                val newVz = velocity.z * 0.5
                
                // Hard clamp at 50 m/s (~180 km/h) safety bound
                velocity = Vec3(
                    newVx.coerceIn(-50.0, 50.0),
                    newVy.coerceIn(-50.0, 50.0),
                    newVz.coerceIn(-50.0, 50.0)
                )

                lastGnssEast = gnssEast
                lastGnssNorth = gnssNorth
                lastGnssTimestampNanos = timestampNanos
            }
        } else {
            // Initial fix: record anchor and decay lateral/vertical velocity
            velocity = Vec3(
                velocity.x.coerceIn(-50.0, 50.0),
                (velocity.y * 0.5).coerceIn(-50.0, 50.0),
                (velocity.z * 0.5).coerceIn(-50.0, 50.0)
            )
            lastGnssEast = gnssEast
            lastGnssNorth = gnssNorth
            lastGnssTimestampNanos = timestampNanos
        }
    }

    fun getState(): EKFState {
        return EKFState(position, velocity, heading, covariance, lastTimestampNanos)
    }
}
