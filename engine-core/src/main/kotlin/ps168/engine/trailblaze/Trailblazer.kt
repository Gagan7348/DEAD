package ps168.engine.trailblaze

import ps168.engine.mapmatch.HmmMapMatcher
import ps168.engine.mapmatch.graph.DynamicTrailGraph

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

    fun startRecording() {
        state = TrailblazeState.RECORDING
        trailGraph = DynamicTrailGraph(nodeSpacingMeters = 15.0)
        retraceBuffer.clear()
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
        println("Trailblazer: Started RETRACING on graph of ${trailGraph.getGraphSize()} nodes.")
    }

    fun stop() {
        state = TrailblazeState.IDLE
        retraceBuffer.clear()
        println("Trailblazer: Stopped.")
    }

    /**
     * Feed the latest EKF position into the Trailblazer.
     * @return MatchResult if retracing and a match is found, null otherwise.
     */
    fun update(timestampSec: Double, east: Double, north: Double): HmmMapMatcher.MatchResult? {
        when (state) {
            TrailblazeState.IDLE -> return null
            
            TrailblazeState.RECORDING -> {
                trailGraph.addPoint(east, north)
                return null
            }
            
            TrailblazeState.RETRACING -> {
                // Buffer observations and run Viterbi on a sliding window
                // In a real live app, Viterbi needs a small window to resolve ambiguity.
                // For this standalone engine test, we can just buffer and process chunks.
                retraceBuffer.add(HmmMapMatcher.Observation(timestampSec, east, north))

                if (retraceBuffer.size >= 10) {
                    val results = mapMatcher?.match(retraceBuffer)
                    // Keep the last point for overlap context in the next batch
                    val lastObs = retraceBuffer.last()
                    retraceBuffer.clear()
                    retraceBuffer.add(lastObs)

                    return results?.lastOrNull()
                }
                return null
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
