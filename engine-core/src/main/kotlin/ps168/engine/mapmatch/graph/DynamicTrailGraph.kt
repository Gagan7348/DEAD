package ps168.engine.mapmatch.graph

import kotlin.math.sqrt

/**
 * A dynamic navigation graph that is built in real-time as the vehicle travels.
 * Used for Trailblaze Mode where the user records their own path.
 *
 * It subsamples raw EKF points to avoid creating an unnecessarily dense graph,
 * dropping nodes roughly every [nodeSpacingMeters].
 */
class DynamicTrailGraph(private val nodeSpacingMeters: Double = 10.0) : NavGraph {
    private val nodes = mutableListOf<NavNode>()
    private val edges = mutableListOf<NavEdge>()
    private var edgeIdCounter = 0L

    /**
     * Add a raw position observation to the trail graph.
     * The point is only added if it is at least [nodeSpacingMeters] away from the last node.
     */
    fun addPoint(east: Double, north: Double) {
        if (nodes.isEmpty()) {
            nodes.add(NavNode(nodes.size.toLong(), east, north))
            return
        }

        val lastNode = nodes.last()
        val dist = lastNode.distanceTo(east, north)

        if (dist >= nodeSpacingMeters) {
            val newNode = NavNode(nodes.size.toLong(), east, north)
            nodes.add(newNode)

            // Connect last node to new node (bidirectional because we might retrace backwards!)
            val forwardEdge = NavEdge(edgeIdCounter++, lastNode, newNode, dist)
            val backwardEdge = NavEdge(edgeIdCounter++, newNode, lastNode, dist)
            
            edges.add(forwardEdge)
            edges.add(backwardEdge)
        }
    }

    override fun getEdgesWithinRadius(east: Double, north: Double, radiusMeters: Double): List<NavEdge> {
        // Brute force for now. A KD-Tree would be better for a production Android app.
        return edges.filter { it.perpendicularDistance(east, north) <= radiusMeters }
    }

    override fun shortestPathDistance(from: NavEdge, to: NavEdge): Double {
        if (from.id == to.id) return 0.0

        // In a purely linear trailblaze graph, shortest path is just
        // walking the node index difference. 
        // We'll use a simple approximation since it's a linear chain:
        // just straight-line distance, since the user drove it.
        val de = to.from.east - from.to.east
        val dn = to.from.north - from.to.north
        return sqrt(de * de + dn * dn)
    }

    override fun getAllEdges(): List<NavEdge> = edges.toList()

    override fun getAllNodes(): List<NavNode> = nodes.toList()

    fun getGraphSize(): Int = nodes.size
}
