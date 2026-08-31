package ps168.engine.ekf

import ps168.engine.contracts.Vec3
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertTrue

class DeadReckoningEKFTest {

    @Test
    fun testInitialization() {
        val ekf = DeadReckoningEKF()
        ekf.initialize(Vec3(1.0, 2.0, 3.0), 0.5, 1000L)

        val state = ekf.getState()
        assertEquals(1.0, state.positionEnu.x)
        assertEquals(2.0, state.positionEnu.y)
        assertEquals(3.0, state.positionEnu.z)
        assertEquals(0.5, state.headingRad)
        assertEquals(0.0, state.velocityBody.x)
    }

    @Test
    fun testPredictionDtBounds() {
        val ekf = DeadReckoningEKF()
        ekf.initialize(Vec3.ZERO, 0.0, 1_000_000_000L) // 1 second

        // Advance by 0.1s
        ekf.predict(Vec3(1.0, 0.0, 0.0), Vec3.ZERO, 1_100_000_000L)
        assertTrue(ekf.getState().velocityBody.x > 0.0)

        val velXAfterValidPredict = ekf.getState().velocityBody.x

        // Advance by 5.0s (should be skipped due to dt > 1.0 bound)
        ekf.predict(Vec3(1.0, 0.0, 0.0), Vec3.ZERO, 6_100_000_000L)
        assertEquals(velXAfterValidPredict, ekf.getState().velocityBody.x)
        
        // Ensure timestamp was updated so next valid dt works
        assertEquals(6_100_000_000L, ekf.getState().timestampNanos)
    }

    @Test
    fun testCovarianceCapping() {
        val ekf = DeadReckoningEKF()
        ekf.initialize(Vec3.ZERO, 0.0, 0L)
        
        // Force covariance to be near the cap
        ekf.covariance[0, 0] = 999.995
        
        ekf.predict(Vec3.ZERO, Vec3.ZERO, 1_000_000_000L) // 1 second dt adds 0.01
        
        // Should not exceed 1000.0
        val state = ekf.getState()
        assertTrue(state.covariance[0, 0] <= 1000.0)
    }

    @Test
    fun testNHCReducesLateralVelocity() {
        val ekf = DeadReckoningEKF()
        ekf.initialize(Vec3.ZERO, 0.0, 0L)
        
        // Force a non-zero lateral velocity
        ekf.velocity = Vec3(5.0, 2.0, 1.0)
        
        ekf.applyNHC()
        
        val state = ekf.getState()
        assertEquals(5.0, state.velocityBody.x) // Forward is untouched
        assertEquals(0.2, state.velocityBody.y) // Lateral reduced by 90%
        assertEquals(0.1, state.velocityBody.z) // Vertical reduced by 90%
    }

    @Test
    fun testVelocityClampingTo50Ms() {
        val ekf = DeadReckoningEKF()
        ekf.initialize(Vec3.ZERO, 0.0, 1_000_000_000L)

        // Advance by 0.5s with large acceleration (200 * 0.5 = 100 m/s -> clamped to 50 m/s)
        ekf.predict(Vec3(200.0, 100.0, -100.0), Vec3.ZERO, 1_500_000_000L)

        val state = ekf.getState()
        assertEquals(50.0, state.velocityBody.x)
        assertEquals(50.0, state.velocityBody.y)
        assertEquals(-50.0, state.velocityBody.z)
    }

    @Test
    fun testDerivedGnssVelocityBlending() {
        val ekf = DeadReckoningEKF()
        ekf.initialize(Vec3.ZERO, 0.0, 0L)

        // First GNSS fix at t=1.0s, pos=(0, 0)
        ekf.applyGnssMeasurement(0.0, 0.0, 3.0, 1_000_000_000L)
        assertEquals(0.0, ekf.getState().velocityBody.x)

        // Second GNSS fix at t=2.0s, pos=(10, 0) -> derived speed = 10.0 m/s
        ekf.applyGnssMeasurement(10.0, 0.0, 3.0, 2_000_000_000L)

        val state = ekf.getState()
        // Blends derived speed 10.0 with previous vx 0.0 (velBlend = 0.8 -> 8.0 m/s)
        assertEquals(8.0, state.velocityBody.x, 0.01)
    }

    @Test
    fun testVerticalDecayOnGnssUpdate() {
        val ekf = DeadReckoningEKF()
        ekf.initialize(Vec3.ZERO, 0.0, 0L)
        ekf.velocity = Vec3(10.0, 4.0, 6.0)

        // GNSS update decays lateral and vertical velocity by 50%
        ekf.applyGnssMeasurement(0.0, 0.0, 3.0, 1_000_000_000L)

        val state = ekf.getState()
        assertEquals(2.0, state.velocityBody.y, 0.01)
        assertEquals(3.0, state.velocityBody.z, 0.01)
    }

    @Test
    fun testMlVelocityMeasurement() {
        val ekf = DeadReckoningEKF()
        ekf.initialize(Vec3.ZERO, 0.0, 0L)
        ekf.velocity = Vec3(5.0, 0.0, 0.0)

        // Apply ML velocity measurement of 15.0 m/s (90% trust)
        ekf.applyMlVelocityMeasurement(15.0)

        val state = ekf.getState()
        assertEquals(14.0, state.velocityBody.x, 0.01) // 5.0 + 0.9 * (15.0 - 5.0) = 14.0
    }
}
