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
import kotlin.math.PI
import kotlin.math.sqrt
import kotlin.math.atan2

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

    // Cumulative distance tracking
    private var cumulativeDistance: Double = 0.0
    private var lastPositionForDistance: Vec3? = null

    // Last match result cache for smooth retrace
    private var lastMatchResult: ps168.engine.mapmatch.HmmMapMatcher.MatchResult? = null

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

        // 8. Trailblaze Matching
        val matchResult = trailblazer.update(
            sample.timestampNanos / 1_000_000_000.0,
            state.positionEnu.x,
            state.positionEnu.y
        )

        // Cache match result for smooth retrace
        if (matchResult != null) {
            lastMatchResult = matchResult
        }

        // 9. Final Position: use match result if retracing, otherwise raw EKF
        val finalPos = if (trailblazer.state == TrailblazeState.RETRACING) {
            // During retrace, use the match result (or cached) for smooth snapping
            val mr = matchResult ?: lastMatchResult
            if (mr != null) {
                Vec3(mr.snappedEast, mr.snappedNorth, state.positionEnu.z)
            } else {
                state.positionEnu
            }
        } else {
            state.positionEnu
        }

        // 10. Cumulative Distance Tracking
        lastPositionForDistance?.let { lastPos ->
            val dx = finalPos.x - lastPos.x
            val dy = finalPos.y - lastPos.y
            val dz = finalPos.z - lastPos.z
            val stepDist = sqrt(dx * dx + dy * dy + dz * dz)
            // Only accumulate if moved more than 0.1m to filter noise
            if (stepDist > 0.1) {
                cumulativeDistance += stepDist
                lastPositionForDistance = finalPos
            }
        } ?: run {
            lastPositionForDistance = finalPos
        }

        // 11. Calculate confidence from EKF covariance trace (x and y uncertainty)
        val posUncertainty = state.covariance[0, 0] + state.covariance[1, 1]
        val confidence = (1.0 / (1.0 + posUncertainty)).toFloat().coerceIn(0.0f, 1.0f)

        // 12. Heading in degrees (0 = North, clockwise)
        var headingDeg = state.headingRad * (180.0 / PI)
        // Normalize to [0, 360)
        headingDeg = ((headingDeg % 360.0) + 360.0) % 360.0

        // 13. Determine Active Map Mode
        val activeMapMode = when (trailblazer.state) {
            TrailblazeState.RECORDING -> MapMode.TRAILBLAZE
            TrailblazeState.RETRACING -> MapMode.TRAILBLAZE
            TrailblazeState.IDLE -> MapMode.CONTINUITY // Default continuity mode when idle
        }

        // 14. Navigation Guidance (retrace mode only)
        var navBearing: Double? = null
        var navDistance: Double? = null
        var navText: String? = null

        if (trailblazer.state == TrailblazeState.RETRACING) {
            val wp = trailblazer.getNextWaypoint(finalPos.x, finalPos.y)
            if (wp != null) {
                navDistance = wp.third
                navBearing = trailblazer.getBearingToNextWaypoint(finalPos.x, finalPos.y)
                if (navBearing != null && navDistance != null) {
                    val dirText = bearingToCompass(navBearing)
                    navText = "HEAD $dirText, ${navDistance.toInt()}m"
                }
            }
        }

        return NavOutput(
            positionEnu = finalPos,
            mode = ps168.engine.contracts.NavMode.valueOf(currentState.name),
            confidence = confidence,
            activeMapMode = activeMapMode,
            headingDeg = headingDeg,
            distanceTraveledM = cumulativeDistance,
            trailblazeState = trailblazer.state.name,
            trailNodeCount = trailblazer.getRecordedNodeCount(),
            navBearingDeg = navBearing,
            navDistanceM = navDistance,
            navDirectionText = navText
        )
    }

    /**
     * Toggles Trailblazer Recording Mode.
     */
    fun setTrailblazeRecording(enabled: Boolean) {
        if (enabled) {
            lastMatchResult = null
            trailblazer.startRecording()
        } else {
            trailblazer.stop()
        }
    }

    /**
     * Toggles Trailblazer Retracing Mode.
     */
    fun setTrailblazeRetracing(enabled: Boolean) {
        if (enabled) {
            lastMatchResult = null
            trailblazer.startRetracing()
        } else {
            trailblazer.stop()
        }
    }

    fun getEKFState(): ps168.engine.contracts.EKFState {
        return ekf.getState()
    }

    fun getTrailblazeState(): TrailblazeState {
        return trailblazer.state
    }

    fun getRecordedNodeCount(): Int {
        return trailblazer.getRecordedNodeCount()
    }

    /**
     * Converts a compass bearing (0-360 degrees) to a human-readable direction.
     */
    private fun bearingToCompass(bearing: Double): String {
        val normalized = ((bearing % 360.0) + 360.0) % 360.0
        return when {
            normalized < 22.5 -> "N"
            normalized < 67.5 -> "NE"
            normalized < 112.5 -> "E"
            normalized < 157.5 -> "SE"
            normalized < 202.5 -> "S"
            normalized < 247.5 -> "SW"
            normalized < 292.5 -> "W"
            normalized < 337.5 -> "NW"
            else -> "N"
        }
    }
}

