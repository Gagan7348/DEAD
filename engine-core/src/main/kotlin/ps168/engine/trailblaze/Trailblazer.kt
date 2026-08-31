package ps168.engine.trailblaze

import ps168.engine.mapmatch.HmmMapMatcher
import ps168.engine.mapmatch.graph.DynamicTrailGraph
import ps168.engine.mapmatch.graph.NavNode
import kotlin.math.sqrt
import kotlin.math.atan2
import kotlin.math.PI

enum class TrailblazeState {
    IDLE,
    RECORDING,
    RETRACING
}

/**
 * Manages the Trailblaze Mode.
 *
 * During RECORDING, it consumes EKF output to build a dynamic graph.
 * During RETRACING, it uses HmmMapMatcher to snap the current EKF position
 * to the recorded graph.
 */
class Trailblazer {
    var state = TrailblazeState.IDLE
        private set

    private var trailGraph = DynamicTrailGraph(nodeSpacingMeters = 15.0)
    private var mapMatcher: HmmMapMatcher? = null

    // For buffering observations during retrace
    private val retraceBuffer = mutableListOf<HmmMapMatcher.Observation>()

    // Cache the last successful match result to prevent null gaps
    private var lastMatchResult: HmmMapMatcher.MatchResult? = null

    // Track the index of the closest trail node for navigation guidance
    private var currentRetraceNodeIndex: Int = 0

    fun startRecording() {
        state = TrailblazeState.RECORDING
        trailGraph = DynamicTrailGraph(nodeSpacingMeters = 15.0)
        retraceBuffer.clear()
        lastMatchResult = null
        currentRetraceNodeIndex = 0
        println("Trailblazer: Started RECORDING.")
    }

    fun startRetracing() {
        if (trailGraph.getGraphSize() < 2) {
            println("Trailblazer WARNING: Cannot start RETRACING, graph is too small.")
            state = TrailblazeState.IDLE
            return
        }
        
        state = TrailblazeState.RETRACING
        mapMatcher = HmmMapMatcher(trailGraph)
        retraceBuffer.clear()
        lastMatchResult = null
        currentRetraceNodeIndex = 0
        println("Trailblazer: Started RETRACING on graph of ${trailGraph.getGraphSize()} nodes.")
    }

    fun stop() {
        state = TrailblazeState.IDLE
        retraceBuffer.clear()
        lastMatchResult = null
        currentRetraceNodeIndex = 0
        println("Trailblazer: Stopped.")
    }

    /**
     * Feed the latest EKF position into the Trailblazer.
     * @return MatchResult if retracing and a match is found/cached, null otherwise.
     */
    fun update(timestampSec: Double, east: Double, north: Double): HmmMapMatcher.MatchResult? {
        when (state) {
            TrailblazeState.IDLE -> return null
            
            TrailblazeState.RECORDING -> {
                trailGraph.addPoint(east, north)
                return null
            }
            
            TrailblazeState.RETRACING -> {
                // Buffer observations and run Viterbi on a sliding window.
                // Reduced from 10 to 3 for much more frequent corrections (~60ms at 50Hz).
                retraceBuffer.add(HmmMapMatcher.Observation(timestampSec, east, north))

                if (retraceBuffer.size >= 3) {
                    val results = mapMatcher?.match(retraceBuffer)
                    // Keep the last point for overlap context in the next batch
                    val lastObs = retraceBuffer.last()
                    retraceBuffer.clear()
                    retraceBuffer.add(lastObs)

                    val newResult = results?.lastOrNull()
                    if (newResult != null) {
                        lastMatchResult = newResult
                        // Update retrace node index based on snapped position
                        updateRetraceNodeIndex(newResult.snappedEast, newResult.snappedNorth)
                        return newResult
                    }
                }
                // Return the last cached match result to prevent position zigzag
                // between raw DR and snapped positions
                return lastMatchResult
            }
        }
    }

    /**
     * Returns the number of nodes recorded in the trail graph.
     */
    fun getRecordedNodeCount(): Int = trailGraph.getGraphSize()

    /**
     * Returns all trail nodes for visualization / elevation access.
     */
    fun getTrailNodes(): List<NavNode> = trailGraph.getAllNodes()

    /**
     * Finds the next waypoint on the trail ahead of the current retrace position.
     * Returns a Triple of (east, north, distanceMeters) or null if unavailable.
     */
    fun getNextWaypoint(currentEast: Double, currentNorth: Double): Triple<Double, Double, Double>? {
        if (state != TrailblazeState.RETRACING) return null
        val nodes = trailGraph.getAllNodes()
        if (nodes.size < 2) return null

        // Find the closest node to current position
        var minDist = Double.MAX_VALUE
        var closestIdx = 0
        for (i in nodes.indices) {
            val d = nodes[i].distanceTo(currentEast, currentNorth)
            if (d < minDist) {
                minDist = d
                closestIdx = i
            }
        }

        // The "next" waypoint is the one after the closest (look ahead)
        val nextIdx = (closestIdx + 1).coerceAtMost(nodes.size - 1)
        if (nextIdx == closestIdx) return null // We're at the end

        val nextNode = nodes[nextIdx]
        val dist = nextNode.distanceTo(currentEast, currentNorth)
        currentRetraceNodeIndex = nextIdx
        return Triple(nextNode.east, nextNode.north, dist)
    }

    /**
     * Computes the bearing (degrees, 0=North, clockwise) from current position
     * to the next waypoint.
     */
    fun getBearingToNextWaypoint(currentEast: Double, currentNorth: Double): Double? {
        val wp = getNextWaypoint(currentEast, currentNorth) ?: return null
        val dE = wp.first - currentEast
        val dN = wp.second - currentNorth
        val bearingRad = atan2(dE, dN) // atan2(east, north) gives bearing from north
        var bearingDeg = bearingRad * (180.0 / PI)
        if (bearingDeg < 0) bearingDeg += 360.0
        return bearingDeg
    }

    private fun updateRetraceNodeIndex(snappedEast: Double, snappedNorth: Double) {
        val nodes = trailGraph.getAllNodes()
        if (nodes.isEmpty()) return
        var minDist = Double.MAX_VALUE
        for (i in nodes.indices) {
            val d = nodes[i].distanceTo(snappedEast, snappedNorth)
            if (d < minDist) {
                minDist = d
                currentRetraceNodeIndex = i
            }
        }
    }

    /**
     * Helper for batch processing a full retrace (used in evaluation).
     */
    fun batchRetrace(observations: List<HmmMapMatcher.Observation>): List<HmmMapMatcher.MatchResult> {
        if (state != TrailblazeState.RETRACING || mapMatcher == null) return emptyList()
        return mapMatcher!!.match(observations)
    }
}
