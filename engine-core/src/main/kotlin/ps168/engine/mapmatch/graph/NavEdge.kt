package ps168.engine.mapmatch.graph

import kotlin.math.sqrt

/**
 * A directed edge (road segment) in the navigation graph.
 *
 * @param id Unique identifier for this edge.
 * @param from Source node.
 * @param to Destination node.
 * @param lengthMeters Pre-computed length of this edge in meters.
 */
data class NavEdge(
    val id: Long,
    val from: NavNode,
    val to: NavNode,
    val lengthMeters: Double = from.distanceTo(to)
) {
    /**
     * Compute the perpendicular (orthogonal) distance from a point (e, n) to this edge segment.
     * This is the core geometric operation for the HMM emission probability.
     */
    fun perpendicularDistance(e: Double, n: Double): Double {
        val dx = to.east - from.east
        val dy = to.north - from.north
        val lenSq = dx * dx + dy * dy

        if (lenSq < 1e-12) {
            // Degenerate edge (zero length) — just return distance to the from-node
            return from.distanceTo(e, n)
        }

        // Project point onto the line defined by the edge, clamped to [0, 1]
        var t = ((e - from.east) * dx + (n - from.north) * dy) / lenSq
        t = t.coerceIn(0.0, 1.0)

        val projE = from.east + t * dx
        val projN = from.north + t * dy

        val de = e - projE
        val dn = n - projN
        return sqrt(de * de + dn * dn)
    }

    /**
     * Project a point onto this edge and return the projected ENU coordinates.
     */
    fun projectPoint(e: Double, n: Double): Pair<Double, Double> {
        val dx = to.east - from.east
        val dy = to.north - from.north
        val lenSq = dx * dx + dy * dy

        if (lenSq < 1e-12) {
            return Pair(from.east, from.north)
        }

        var t = ((e - from.east) * dx + (n - from.north) * dy) / lenSq
        t = t.coerceIn(0.0, 1.0)

        return Pair(from.east + t * dx, from.north + t * dy)
    }
}
