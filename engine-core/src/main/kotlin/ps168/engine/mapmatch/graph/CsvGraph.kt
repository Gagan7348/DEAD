package ps168.engine.mapmatch.graph

import java.io.File
import kotlin.math.abs
import kotlin.math.sqrt

/**
 * A simple NavGraph implementation that loads a road network from a CSV file.
 *
 * CSV format: from_id,from_east,from_north,to_id,to_east,to_north
 *
 * This is used for testing the HMM map matcher against a known road graph
 * (e.g., generated from GPS ground truth of a test drive).
 *
 * For production Android use, this would be replaced by an OSM parser.
 */
class CsvGraph(csvPath: String) : NavGraph {

    private val nodes = mutableMapOf<Long, NavNode>()
    private val edges = mutableListOf<NavEdge>()
    private val adjacency = mutableMapOf<Long, MutableList<NavEdge>>() // nodeId -> outgoing edges

    init {
        val file = File(csvPath)
        if (file.exists()) {
            val lines = file.readLines().drop(1) // skip header
            var edgeId = 0L

            for (line in lines) {
                val parts = line.split(",")
                if (parts.size < 6) continue

                val fromId = parts[0].trim().toLongOrNull() ?: continue
                val fromEast = parts[1].trim().toDoubleOrNull() ?: continue
                val fromNorth = parts[2].trim().toDoubleOrNull() ?: continue
                val toId = parts[3].trim().toLongOrNull() ?: continue
                val toEast = parts[4].trim().toDoubleOrNull() ?: continue
                val toNorth = parts[5].trim().toDoubleOrNull() ?: continue

                val fromNode = nodes.getOrPut(fromId) { NavNode(fromId, fromEast, fromNorth) }
                val toNode = nodes.getOrPut(toId) { NavNode(toId, toEast, toNorth) }

                val edge = NavEdge(edgeId++, fromNode, toNode)
                edges.add(edge)

                adjacency.getOrPut(fromId) { mutableListOf() }.add(edge)

                // Add reverse edge for bidirectional roads
                val reverseEdge = NavEdge(edgeId++, toNode, fromNode)
                edges.add(reverseEdge)
                adjacency.getOrPut(toId) { mutableListOf() }.add(reverseEdge)
            }

            println("CsvGraph loaded: ${nodes.size} nodes, ${edges.size} edges from ${file.name}")
        } else {
            println("WARNING: CsvGraph file not found: $csvPath")
        }
    }

    override fun getEdgesWithinRadius(east: Double, north: Double, radiusMeters: Double): List<NavEdge> {
        // Simple brute-force search (fine for small graphs; for production, use a spatial index)
        return edges.filter { edge ->
            edge.perpendicularDistance(east, north) <= radiusMeters
        }
    }

    override fun shortestPathDistance(from: NavEdge, to: NavEdge): Double {
        if (from.id == to.id) return 0.0

        // Simple BFS/Dijkstra on the graph to find shortest path distance
        // For small test graphs, BFS with accumulated distance is sufficient
        val visited = mutableSetOf<Long>()
        // Priority queue: (accumulated distance, current node ID)
        val queue = java.util.PriorityQueue<Pair<Double, Long>>(compareBy { it.first })

        queue.add(Pair(0.0, from.to.id))
        visited.add(from.from.id)

        val targetNodeId = to.from.id
        val maxSearchDist = 5000.0 // Don't search further than 5km

        while (queue.isNotEmpty()) {
            val (dist, nodeId) = queue.poll()

            if (nodeId == targetNodeId) {
                return dist
            }

            if (dist > maxSearchDist) continue
            if (nodeId in visited) continue
            visited.add(nodeId)

            val outEdges = adjacency[nodeId] ?: continue
            for (edge in outEdges) {
                if (edge.to.id !in visited) {
                    queue.add(Pair(dist + edge.lengthMeters, edge.to.id))
                }
            }
        }

        // If the graph is very simple (sequential chain), just use straight-line distance
        // as a fallback to avoid failing on disconnected components
        val de = to.from.east - from.to.east
        val dn = to.from.north - from.to.north
        return sqrt(de * de + dn * dn)
    }

    override fun getAllEdges(): List<NavEdge> = edges.toList()

    override fun getAllNodes(): List<NavNode> = nodes.values.toList()
}
