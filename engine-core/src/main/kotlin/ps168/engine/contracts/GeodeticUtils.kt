package ps168.engine.contracts

import kotlin.math.PI
import kotlin.math.cos

/**
 * Utility for geodetic coordinate transformations (Rung 1/3).
 */
object GeodeticUtils {
    private const val EARTH_RADIUS = 6378137.0

    /**
     * Converts WGS84 Geodetic coordinates (Lat, Lon) to local ENU meters
     * relative to a session origin.
     * 
     * Uses a local tangent plane approximation (equirectangular projection),
     * which is accurate for short-range navigation (< 10km).
     */
    fun latLonToEnu(
        latDeg: Double,
        lonDeg: Double,
        originLatDeg: Double,
        originLonDeg: Double
    ): Vec3 {
        val dLat = (latDeg - originLatDeg) * (PI / 180.0)
        val dLon = (lonDeg - originLonDeg) * (PI / 180.0)
        
        val north = dLat * EARTH_RADIUS
        val east = dLon * EARTH_RADIUS * cos(originLatDeg * (PI / 180.0))
        
        return Vec3(east, north, 0.0)
    }
}
