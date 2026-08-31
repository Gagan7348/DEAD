package ps168.app.sensors

import android.content.Context
import android.hardware.Sensor
import android.hardware.SensorEvent
import android.hardware.SensorEventListener
import android.hardware.SensorManager
import android.location.Location
import android.location.LocationListener
import android.location.LocationManager
import android.os.SystemClock
import ps168.engine.contracts.GnssFix
import ps168.engine.contracts.RawSensorSample
import ps168.engine.contracts.Vec3

class SensorManagerWrapper(context: Context, private val onSample: (RawSensorSample) -> Unit) : SensorEventListener, LocationListener {

    private val sensorManager = context.getSystemService(Context.SENSOR_SERVICE) as SensorManager
    private val locationManager = context.getSystemService(Context.LOCATION_SERVICE) as LocationManager

    private var latestAccel: Vec3? = null
    private var latestGyro: Vec3? = null
    private var latestMag: Vec3? = null
    private var latestBaro: Float? = null
    private var latestGnss: GnssFix? = null
    private var gnssReceivedTimeNanos: Long = 0L

    // GNSS staleness timeout: 2 seconds in nanoseconds
    private val GNSS_STALENESS_TIMEOUT_NS = 2_000_000_000L

    fun start() {
        val accel = sensorManager.getDefaultSensor(Sensor.TYPE_ACCELEROMETER)
        val gyro = sensorManager.getDefaultSensor(Sensor.TYPE_GYROSCOPE)
        val mag = sensorManager.getDefaultSensor(Sensor.TYPE_MAGNETIC_FIELD)
        val baro = sensorManager.getDefaultSensor(Sensor.TYPE_PRESSURE)

        accel?.let { sensorManager.registerListener(this, it, SensorManager.SENSOR_DELAY_GAME) }
        gyro?.let { sensorManager.registerListener(this, it, SensorManager.SENSOR_DELAY_GAME) }
        mag?.let { sensorManager.registerListener(this, it, SensorManager.SENSOR_DELAY_GAME) }
        baro?.let { sensorManager.registerListener(this, it, SensorManager.SENSOR_DELAY_GAME) }

        try {
            locationManager.requestLocationUpdates(LocationManager.GPS_PROVIDER, 1000L, 0f, this)
        } catch (e: SecurityException) {
            // Permissions should be handled by activity
        }
    }

    fun stop() {
        sensorManager.unregisterListener(this)
        locationManager.removeUpdates(this)
    }

    override fun onSensorChanged(event: SensorEvent) {
        var shouldEmit = false
        when (event.sensor.type) {
            Sensor.TYPE_ACCELEROMETER -> {
                latestAccel = Vec3(event.values[0].toDouble(), event.values[1].toDouble(), event.values[2].toDouble())
                shouldEmit = true
            }
            Sensor.TYPE_GYROSCOPE -> {
                latestGyro = Vec3(event.values[0].toDouble(), event.values[1].toDouble(), event.values[2].toDouble())
            }
            Sensor.TYPE_MAGNETIC_FIELD -> {
                latestMag = Vec3(event.values[0].toDouble(), event.values[1].toDouble(), event.values[2].toDouble())
            }
            Sensor.TYPE_PRESSURE -> {
                latestBaro = event.values[0]
            }
        }

        if (shouldEmit && latestAccel != null && latestGyro != null) {
            // Check GNSS staleness: discard fix if it's older than 2 seconds
            val currentTimeNanos = SystemClock.elapsedRealtimeNanos()
            val gnssForThisSample = if (latestGnss != null &&
                (currentTimeNanos - gnssReceivedTimeNanos) < GNSS_STALENESS_TIMEOUT_NS) {
                latestGnss
            } else {
                null
            }

            val sample = RawSensorSample(
                timestampNanos = event.timestamp,
                accel = latestAccel!!,
                gyro = latestGyro!!,
                mag = latestMag,
                baroPressureHpa = latestBaro,
                gnss = gnssForThisSample
            )
            onSample(sample)

            // Consume and clear the GNSS fix after use.
            // This ensures the engine sees "no GNSS this tick" when no new fix arrives,
            // allowing the GNSS state machine to correctly transition to DEAD_RECKONING.
            latestGnss = null
        }
    }

    override fun onAccuracyChanged(sensor: Sensor?, accuracy: Int) {}

    override fun onLocationChanged(location: Location) {
        latestGnss = GnssFix(
            latitudeDeg = location.latitude,
            longitudeDeg = location.longitude,
            altitudeM = if (location.hasAltitude()) location.altitude else null,
            accuracyM = location.accuracy,
            speedMps = if (location.hasSpeed()) location.speed else null,
            bearingDeg = if (location.hasBearing()) location.bearing else null,
            timestampNanos = location.elapsedRealtimeNanos
        )
        gnssReceivedTimeNanos = SystemClock.elapsedRealtimeNanos()
    }
}

