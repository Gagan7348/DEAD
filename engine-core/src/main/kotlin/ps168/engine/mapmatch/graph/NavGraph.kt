package ps168.engine.mapmatch.graph

/**
 * Interface for a navigation graph.
 *
 * This abstraction lets the same HMM map matcher work against:
 *  - An OSM road network (Continuity Mode)
 *  - A previously recorded breadcrumb trail (Trailblaze Mode)
 *
 * Implementations must provide spatial querying and shortest-path distance.
 */
interface NavGraph {
    /**
     * Return all edges whose bounding box is within `radiusMeters` of (east, north).
     * This is used to find candidate edges for a given EKF position.
     */
    fun getEdgesWithinRadius(east: Double, north: Double, radiusMeters: Double): List<NavEdge>

    /**
     * Compute the shortest-path distance (in meters) along the graph between two edges.
     * The distance is measured from the closest point on edgeA to the closest point on edgeB.
     *
     * This is used for the HMM transition probability: the route distance
     * should roughly equal the great-circle (straight-line) distance for a correct match.
     *
     * Returns Double.MAX_VALUE if no path exists.
     */
    fun shortestPathDistance(from: NavEdge, to: NavEdge): Double

    /**
     * Return all edges in the graph. Useful for small graphs (e.g. Trailblaze trails).
     */
    fun getAllEdges(): List<NavEdge>

    /**
     * Return all nodes in the graph.
     */
    fun getAllNodes(): List<NavNode>
}
