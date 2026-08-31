package ps168.app

import ps168.engine.contracts.NavOutput
import ps168.engine.contracts.RawSensorSample
import ps168.engine.contracts.Vec3
import ps168.engine.contracts.MapMode
import ps168.engine.contracts.GeodeticUtils
import ps168.engine.ekf.DeadReckoningEKF
import ps168.engine.ekf.StationaryDetector
import ps168.engine.orientation.MountCalibration
import ps168.engine.preprocessing.ImuPreprocessor
import ps168.engine.outage.GnssStateMachine
import ps168.engine.outage.GnssState
import ps168.engine.trailblaze.Trailblazer
import ps168.engine.trailblaze.TrailblazeState

class EngineManager {

    private val preprocessor = ImuPreprocessor()
    private val mountCal = MountCalibration()
    private val ekf = DeadReckoningEKF()
    private val statDetector = StationaryDetector(windowSize = 20, varianceThreshold = 0.1)
    private val gnssStateMachine = GnssStateMachine()
    private val trailblazer = Trailblazer()

    private var isFirst = true
    private var originLat: Double? = null
    private var originLon: Double? = null

    fun processSample(sample: RawSensorSample): NavOutput {
        val rawAccel = sample.accel
        val rawGyro = sample.gyro

        // 1. Preprocessing
        val filteredAccelDevice = preprocessor.processAccel(rawAccel)
        val filteredGyroDevice = preprocessor.processGyro(rawGyro)

        // 2. Orientation
        var accelBody = mountCal.toBodyFrame(filteredAccelDevice)
        val gyroBody = mountCal.toBodyFrame(filteredGyroDevice)
        accelBody = Vec3(accelBody.x, accelBody.y, accelBody.z - 9.80665) // Subtract gravity

        // 3. Init
        if (isFirst) {
            ekf.initialize(Vec3.ZERO, 0.0, sample.timestampNanos)
            isFirst = false
        }

        // 4. Update GNSS State
        val gnss = sample.gnss
        val gnssAcc = gnss?.accuracyM?.toDouble()
        gnssStateMachine.update(sample.timestampNanos, gnssAcc)
        val currentState = gnssStateMachine.currentState

        // 5. Predict
        ekf.predict(accelBody, gyroBody, sample.timestampNanos)

        // 6. Constraints Update (Applied in ALL modes)
        if (statDetector.isStationary(rawAccel)) {
            ekf.applyStationaryConstraints()
        } else {
            ekf.applyNHC()
        }

        // 7. GNSS Measurement Update (When GNSS is available and good)
        if ((currentState == GnssState.GNSS_GOOD || currentState == GnssState.REACQUIRED) && gnss != null && gnssAcc != null) {
            if (originLat == null) {
                originLat = gnss.latitudeDeg
                originLon = gnss.longitudeDeg
            }

            val enu = GeodeticUtils.latLonToEnu(
                gnss.latitudeDeg,
                gnss.longitudeDeg,
                originLat!!,
                originLon!!
            )
            ekf.applyGnssMeasurement(enu.x, enu.y, gnssAcc, sample.timestampNanos)
        }

        val state = ekf.getState()

        // 7. Trailblaze Matching (Rung 5)
        val matchResult = trailblazer.update(
            sample.timestampNanos / 1_000_000_000.0,
            state.positionEnu.x,
            state.positionEnu.y
        )

        // 8. Final Output Formatting
        val finalPos = matchResult?.let { Vec3(it.snappedEast, it.snappedNorth, state.positionEnu.z) }
            ?: state.positionEnu

        // Calculate confidence from EKF covariance trace (x and y uncertainty)
        val posUncertainty = state.covariance[0, 0] + state.covariance[1, 1]
        val confidence = (1.0 / (1.0 + posUncertainty)).toFloat().coerceIn(0.0f, 1.0f)

        val activeMapMode = if (trailblazer.state == TrailblazeState.RETRACING) {
            MapMode.TRAILBLAZE
        } else {
            MapMode.CONTINUITY
        }

        return NavOutput(
            positionEnu = finalPos,
            mode = ps168.engine.contracts.NavMode.valueOf(currentState.name),
            confidence = confidence,
            activeMapMode = activeMapMode
        )
    }

    /**
     * Toggles Trailblazer Recording Mode.
     */
    fun setTrailblazeRecording(enabled: Boolean) {
        if (enabled) trailblazer.startRecording() else trailblazer.stop()
    }

    /**
     * Toggles Trailblazer Retracing Mode.
     */
    fun setTrailblazeRetracing(enabled: Boolean) {
        if (enabled) trailblazer.startRetracing() else trailblazer.stop()
    }

    fun getEKFState(): ps168.engine.contracts.EKFState {
        return ekf.getState()
    }
}
