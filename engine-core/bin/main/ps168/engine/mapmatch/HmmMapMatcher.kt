package ps168.engine.mapmatch

import ps168.engine.mapmatch.graph.NavEdge
import ps168.engine.mapmatch.graph.NavGraph
import kotlin.math.abs
import kotlin.math.exp
import kotlin.math.ln
import kotlin.math.sqrt

/**
 * HMM-based Map Matcher using Viterbi decoding (Newson & Krumm, 2009).
 *
 * Given a sequence of noisy EKF position observations and a road graph,
 * this module finds the most probable sequence of road edges the vehicle
 * actually traveled on.
 *
 * The algorithm is graph-agnostic: it works with any [NavGraph] implementation,
 * enabling both Continuity Mode (OSM) and Trailblaze Mode (recorded trail).
 *
 * @param graph The navigation graph to match against.
 * @param sigmaEmission Standard deviation of the GPS/EKF position noise (meters).
 *                      Controls how quickly the emission probability falls off with distance.
 * @param betaTransition Controls the transition probability sensitivity to route vs
 *                       straight-line distance mismatch (meters).
 * @param candidateRadius Maximum distance (meters) to search for candidate edges around each observation.
 */
class HmmMapMatcher(
    private val graph: NavGraph,
    private val sigmaEmission: Double = 20.0,
    private val betaTransition: Double = 5.0,
    private val candidateRadius: Double = 100.0
) {
    /**
     * A single observation point from the EKF trajectory.
     */
    data class Observation(
        val timestampSec: Double,
        val east: Double,
        val north: Double
    )

    /**
     * Result of map matching: a sequence of matched positions snapped to road edges.
     */
    data class MatchResult(
        val timestampSec: Double,
        val snappedEast: Double,
        val snappedNorth: Double,
        val matchedEdgeId: Long,
        val distanceToEdge: Double
    )

    /**
     * Internal trellis node for Viterbi decoding.
     */
    private data class TrellisNode(
        val edge: NavEdge,
        val logProb: Double,
        val prevEdge: NavEdge?
    )

    /**
     * Run the Viterbi algorithm on a sequence of observations.
     *
     * @param observations List of EKF position observations in chronological order.
     * @return List of [MatchResult] with snapped positions, or empty if matching fails.
     */
    fun match(observations: List<Observation>): List<MatchResult> {
        if (observations.isEmpty()) return emptyList()

        // The trellis: for each timestep, a map from edge ID to the best TrellisNode
        val trellis = mutableListOf<Map<Long, TrellisNode>>()

        // --- Step 1: Initialize the first timestep ---
        val firstObs = observations[0]
        val firstCandidates = graph.getEdgesWithinRadius(firstObs.east, firstObs.north, candidateRadius)

        if (firstCandidates.isEmpty()) {
            println("MAP MATCH WARNING: No candidate edges found for first observation at (${firstObs.east}, ${firstObs.north})")
            return emptyList()
        }

        val firstColumn = mutableMapOf<Long, TrellisNode>()
        for (edge in firstCandidates) {
            val dist = edge.perpendicularDistance(firstObs.east, firstObs.north)
            val logEmission = logEmissionProb(dist)
            firstColumn[edge.id] = TrellisNode(edge, logEmission, null)
        }
        trellis.add(firstColumn)

        // --- Step 2: Forward pass through all subsequent observations ---
        for (t in 1 until observations.size) {
            val obs = observations[t]
            val prevObs = observations[t - 1]
            val candidates = graph.getEdgesWithinRadius(obs.east, obs.north, candidateRadius)

            if (candidates.isEmpty()) {
                // No candidates at this timestep — carry forward previous column unchanged
                // This handles brief moments where the EKF drifts off-road
                trellis.add(trellis.last())
                continue
            }

            val straightLineDist = straightLineDistance(prevObs.east, prevObs.north, obs.east, obs.north)
            val prevColumn = trellis[t - 1]

            val currentColumn = mutableMapOf<Long, TrellisNode>()

            for (candidateEdge in candidates) {
                val dist = candidateEdge.perpendicularDistance(obs.east, obs.north)
                val logEmission = logEmissionProb(dist)

                var bestLogProb = Double.NEGATIVE_INFINITY
                var bestPrevEdge: NavEdge? = null

                for ((_, prevNode) in prevColumn) {
                    val routeDist = graph.shortestPathDistance(prevNode.edge, candidateEdge)
                    val logTransition = logTransitionProb(straightLineDist, routeDist)
                    val totalLogProb = prevNode.logProb + logTransition + logEmission

                    if (totalLogProb > bestLogProb) {
                        bestLogProb = totalLogProb
                        bestPrevEdge = prevNode.edge
                    }
                }

                if (bestLogProb > Double.NEGATIVE_INFINITY) {
                    currentColumn[candidateEdge.id] = TrellisNode(candidateEdge, bestLogProb, bestPrevEdge)
                }
            }

            if (currentColumn.isEmpty()) {
                // All transitions were impossible — carry forward
                trellis.add(trellis.last())
            } else {
                trellis.add(currentColumn)
            }
        }

        // --- Step 3: Backtrace to find the most probable sequence ---
        val results = mutableListOf<MatchResult>()

        // Find the best final state
        val lastColumn = trellis.last()
        var bestFinalNode = lastColumn.values.maxByOrNull { it.logProb } ?: return emptyList()

        // Walk backward through the trellis
        val matchedEdges = mutableListOf<NavEdge>()
        matchedEdges.add(bestFinalNode.edge)

        for (t in trellis.size - 2 downTo 0) {
            val prevEdge = bestFinalNode.prevEdge
            if (prevEdge != null && trellis[t].containsKey(prevEdge.id)) {
                bestFinalNode = trellis[t][prevEdge.id]!!
                matchedEdges.add(bestFinalNode.edge)
            } else {
                // Fallback: use the best node at this timestep
                bestFinalNode = trellis[t].values.maxByOrNull { it.logProb } ?: break
                matchedEdges.add(bestFinalNode.edge)
            }
        }

        matchedEdges.reverse()

        // --- Step 4: Project observations onto matched edges ---
        for (i in observations.indices) {
            if (i < matchedEdges.size) {
                val obs = observations[i]
                val edge = matchedEdges[i]
                val (snapE, snapN) = edge.projectPoint(obs.east, obs.north)
                val dist = edge.perpendicularDistance(obs.east, obs.north)

                results.add(MatchResult(obs.timestampSec, snapE, snapN, edge.id, dist))
            }
        }

        return results
    }

    /**
     * Log-space emission probability: P(observation | road edge).
     * Modeled as a zero-mean Gaussian with sigma = sigmaEmission.
     */
    private fun logEmissionProb(perpendicularDist: Double): Double {
        return -(perpendicularDist * perpendicularDist) / (2.0 * sigmaEmission * sigmaEmission)
    }

    /**
     * Log-space transition probability: P(edgeB | edgeA).
     * Based on the absolute difference between the route distance and
     * the straight-line distance between consecutive observations.
     */
    private fun logTransitionProb(straightLineDist: Double, routeDist: Double): Double {
        if (routeDist >= Double.MAX_VALUE / 2) {
            return -100.0 // Very unlikely transition (no route exists)
        }
        val diff = abs(routeDist - straightLineDist)
        return -diff / betaTransition
    }

    private fun straightLineDistance(e1: Double, n1: Double, e2: Double, n2: Double): Double {
        val de = e2 - e1
        val dn = n2 - n1
        return sqrt(de * de + dn * dn)
    }
}
