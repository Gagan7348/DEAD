package ps168.engine.orientation

import ps168.engine.contracts.Matrix
import ps168.engine.contracts.Vec3
import kotlin.math.cos
import kotlin.math.sin
import kotlin.math.sqrt
import kotlin.math.atan2

/**
 * Handles device-to-body frame alignment (Mount Calibration).
 *
 * The master prompt specifies aligning the body frame as:
 * - X: Forward
 * - Y: Left
 * - Z: Up
 * 
 * And the calibration uses Gravity + GNSS-correlation.
 */
class MountCalibration {
    
    // 3x3 Rotation matrix from device frame to body frame
    private var rDeviceToBody = Matrix.identity(3)
    var isCalibrated = false
        private set

    /**
     * Calibrate mount based on average stationary gravity vector.
     * 
     * @param gravityDevice The average accelerometer vector while stationary.
     *                      On Android, this is roughly +9.8 m/s^2 UP for a flat device.
     */
    fun calibrateFromGravity(gravityDevice: Vec3) {
        // Z-axis in body frame should be pointing UP.
        // The accelerometer measures the reaction force, which points UP when stationary.
        val gNorm = gravityDevice.norm()
        if (gNorm < 1.0) return // Invalid gravity vector
        
        val zDir = Vec3(gravityDevice.x / gNorm, gravityDevice.y / gNorm, gravityDevice.z / gNorm)
        
        // For the forward (X) axis, we need a reference. In a real vehicle, we correlate with GNSS
        // or assume the phone is mostly upright/flat. 
        // For now, assume the phone's Y-axis is roughly the vehicle's forward axis, or we project 
        // a default forward vector and orthogonalize it using cross products.
        // Let's assume the phone's physical top (Device Y) is pointed generally forward.
        var assumedFwd = Vec3(0.0, 1.0, 0.0)
        
        // If phone is flat (Z is mostly gravity), Y is forward.
        // We ensure orthogonality: Y_body = Z_body x X_body
        
        // Left (Y_body) = Up (Z_body) cross Forward (assumedFwd)
        var yDir = zDir.cross(assumedFwd)
        val yNorm = yDir.norm()
        
        if (yNorm < 0.1) {
            // Degenerate case (e.g. phone is standing straight up, Y is parallel to Z)
            // Use Device Z as forward
            assumedFwd = Vec3(0.0, 0.0, 1.0)
            yDir = zDir.cross(assumedFwd)
        }
        
        yDir = yDir / yDir.norm()
        
        // True forward (X_body) = Left (Y_body) cross Up (Z_body)
        val xDir = yDir.cross(zDir)
        
        // Rotation matrix: rows are the basis vectors of the body frame expressed in device frame
        val r = Matrix(3, 3, doubleArrayOf(
            xDir.x, xDir.y, xDir.z,
            yDir.x, yDir.y, yDir.z,
            zDir.x, zDir.y, zDir.z
        ))
        
        rDeviceToBody = r
        isCalibrated = true
    }

    /**
     * Rotates a vector from the device frame into the aligned vehicle body frame.
     */
    fun toBodyFrame(deviceVec: Vec3): Vec3 {
        if (!isCalibrated) return deviceVec
        
        val rx = rDeviceToBody[0,0] * deviceVec.x + rDeviceToBody[0,1] * deviceVec.y + rDeviceToBody[0,2] * deviceVec.z
        val ry = rDeviceToBody[1,0] * deviceVec.x + rDeviceToBody[1,1] * deviceVec.y + rDeviceToBody[1,2] * deviceVec.z
        val rz = rDeviceToBody[2,0] * deviceVec.x + rDeviceToBody[2,1] * deviceVec.y + rDeviceToBody[2,2] * deviceVec.z
        
        return Vec3(rx, ry, rz)
    }
}
