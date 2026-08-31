package ps168.engine.mapmatch.graph

/**
 * A node in the navigation graph (road junction or waypoint).
 *
 * @param id Unique identifier for this node.
 * @param east East coordinate in local ENU frame (meters).
 * @param north North coordinate in local ENU frame (meters).
 */
data class NavNode(
    val id: Long,
    val east: Double,
    val north: Double
) {
    fun distanceTo(other: NavNode): Double {
        val de = east - other.east
        val dn = north - other.north
        return kotlin.math.sqrt(de * de + dn * dn)
    }

    fun distanceTo(e: Double, n: Double): Double {
        val de = east - e
        val dn = north - n
        return kotlin.math.sqrt(de * de + dn * dn)
    }
}
