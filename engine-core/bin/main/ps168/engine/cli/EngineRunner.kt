package ps168.engine.cli

import ps168.engine.contracts.Vec3
import ps168.engine.ekf.DeadReckoningEKF
import ps168.engine.ekf.StationaryDetector
import ps168.engine.orientation.MountCalibration
import ps168.engine.preprocessing.ImuPreprocessor
import ps168.engine.ekf.MlVelocityEstimator
import ps168.engine.outage.GnssStateMachine
import ps168.engine.outage.GnssState
import ps168.engine.mapmatch.HmmMapMatcher
import ps168.engine.mapmatch.graph.CsvGraph
import ps168.engine.trailblaze.Trailblazer
import ps168.engine.trailblaze.TrailblazeState
import java.io.File
import kotlin.math.sqrt

/**
 * Command-line runner to execute the pipelines on dataset CSVs.
 */
object EngineRunner {
    @JvmStatic
    fun main(args: Array<String>) {
        if (args.size < 2) {
            println("Usage: EngineRunner <input_csv> <output_csv> [onnx_model_path] [simulate_outage] [graph_csv_path] [simulate_trailblaze]")
            return
        }

        val inputFile = File(args[0])
        val outputFile = File(args[1])
        val onnxPath = if (args.size > 2) args[2] else ""
        val simulateOutage = if (args.size > 3) args[3].toBoolean() else false
        val graphCsvPath = if (args.size > 4) args[4] else ""
        val simulateTrailblaze = if (args.size > 5) args[5].toBoolean() else false

        if (!inputFile.exists()) {
            println("Input file not found: ${inputFile.absolutePath}")
            return
        }

        println("Processing: ${inputFile.name}")
        if (simulateOutage) println("Simulating GNSS Outage between 1500s and 3500s.")

        val preprocessor = ImuPreprocessor()
        val mountCal = MountCalibration()
        val ekf = DeadReckoningEKF()
        val statDetector = StationaryDetector(windowSize = 20, varianceThreshold = 0.1)
        val mlEstimator = if (onnxPath.isNotEmpty()) MlVelocityEstimator(onnxPath) else null
        val gnssStateMachine = GnssStateMachine()
        val trailblazer = Trailblazer()
        
        if (simulateTrailblaze) {
            trailblazer.startRecording()
        }

        val lines = inputFile.readLines()
        if (lines.isEmpty()) return

        // Assume first line is header. 
        // Format: timestamp_s,ax,ay,az,gx,gy,gz,gps_east,gps_north,gps_acc
        val dataLines = lines.drop(1)

        // Pass 1: Stationary Calibration (Bias & Gravity)
        // Find the first 200 stationary samples to compute bias and gravity
        var stationaryCount = 0
        var gravitySum = Vec3.ZERO
        var gyroSum = Vec3.ZERO

        for (line in dataLines) {
            val parts = line.split(",")
            if (parts.size < 7) continue
            val ax = parts[1].toDoubleOrNull() ?: continue
            val ay = parts[2].toDoubleOrNull() ?: continue
            val az = parts[3].toDoubleOrNull() ?: continue
            val gx = parts[4].toDoubleOrNull() ?: continue
            val gy = parts[5].toDoubleOrNull() ?: continue
            val gz = parts[6].toDoubleOrNull() ?: continue

            val accel = Vec3(ax, ay, az)
            val gyro = Vec3(gx, gy, gz)

            if (statDetector.isStationary(accel)) {
                gravitySum += accel
                gyroSum += gyro
                stationaryCount++
                if (stationaryCount >= 200) break
            }
        }

        if (stationaryCount > 0) {
            val avgGravity = gravitySum / stationaryCount.toDouble()
            val avgGyro = gyroSum / stationaryCount.toDouble()
            preprocessor.gyroBias = avgGyro
            mountCal.calibrateFromGravity(avgGravity)
            println("Mount Calibrated. Gravity vector: $avgGravity")
        } else {
            println("WARNING: Could not find stationary period for calibration.")
        }

        // Pass 2: EKF Pipeline
        var isFirst = true
        val outputWriter = outputFile.bufferedWriter()
        outputWriter.write("timestamp_s,pos_east,pos_north,pos_up,vx,vy,vz,heading,mode\n")

        // Collect observations for map matching post-processing
        val ekfObservations = mutableListOf<HmmMapMatcher.Observation>()

        for (line in dataLines) {
            val parts = line.split(",")
            if (parts.size < 7) continue
            
            val t_sec = parts[0].toDoubleOrNull() ?: continue
            val ts_nanos = (t_sec * 1_000_000_000).toLong()

            val rawAccel = Vec3(
                parts[1].toDoubleOrNull() ?: 0.0,
                parts[2].toDoubleOrNull() ?: 0.0,
                parts[3].toDoubleOrNull() ?: 0.0
            )
            val rawGyro = Vec3(
                parts[4].toDoubleOrNull() ?: 0.0,
                parts[5].toDoubleOrNull() ?: 0.0,
                parts[6].toDoubleOrNull() ?: 0.0
            )
            
            // GNSS parsing
            var gnssEast = if (parts.size > 7) parts[7].toDoubleOrNull() else null
            var gnssNorth = if (parts.size > 8) parts[8].toDoubleOrNull() else null
            var gnssAcc = if (parts.size > 9) parts[9].toDoubleOrNull() else null
            
            // Apply software GNSS mask if simulating outage (mask from 1500s to 3500s)
            if (simulateOutage && t_sec in 1500.0..3500.0) {
                gnssEast = null
                gnssNorth = null
                gnssAcc = null
            }

            // 1. Preprocessing
            val filteredAccelDevice = preprocessor.processAccel(rawAccel)
            val filteredGyroDevice = preprocessor.processGyro(rawGyro)

            // 2. Orientation
            var accelBody = mountCal.toBodyFrame(filteredAccelDevice)
            val gyroBody = mountCal.toBodyFrame(filteredGyroDevice)
            accelBody = Vec3(accelBody.x, accelBody.y, accelBody.z + 9.80665)

            // 3. EKF Initialization
            if (isFirst) {
                ekf.initialize(Vec3.ZERO, 0.0, ts_nanos)
                isFirst = false
            }

            // 4. Update GNSS State Machine
            gnssStateMachine.update(ts_nanos, gnssAcc)
            val currentState = gnssStateMachine.currentState

            // 5. EKF Prediction
            ekf.predict(accelBody, gyroBody, ts_nanos)

            // 6. EKF Updates based on State
            if (currentState == GnssState.GNSS_GOOD || currentState == GnssState.REACQUIRED) {
                // We have good GNSS, use it to correct the EKF
                if (gnssEast != null && gnssNorth != null && gnssAcc != null) {
                    ekf.applyGnssMeasurement(gnssEast, gnssNorth, gnssAcc)
                }
            } else {
                // DEAD_RECKONING Mode: Rely on Constraints + ML
                if (statDetector.isStationary(rawAccel)) {
                    ekf.applyStationaryConstraints()
                } else {
                    ekf.applyNHC()
                    if (mlEstimator != null) {
                        val predictedSpeed = mlEstimator.estimateSpeed(accelBody, gyroBody)
                        if (predictedSpeed != null) {
                            ekf.applyMlVelocityMeasurement(predictedSpeed)
                        }
                    }
                }
            }

            // Save output
            val state = ekf.getState()
            val outLine = String.format(
                "%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%s\n",
                t_sec,
                state.positionEnu.x, state.positionEnu.y, state.positionEnu.z,
                state.velocityBody.x, state.velocityBody.y, state.velocityBody.z,
                state.headingRad,
                currentState.name
            )
            outputWriter.write(outLine)

            // Collect for map matching (subsample every 10th point for speed)
            if (ekfObservations.size == 0 || (ekfObservations.size % 1 == 0)) {
                ekfObservations.add(HmmMapMatcher.Observation(t_sec, state.positionEnu.x, state.positionEnu.y))
            }

            // Real-time Trailblaze integration
            if (simulateTrailblaze) {
                // In a real scenario, the user toggles RECORD/RETRACE.
                // For this linear dataset, we record the entire drive to build the graph.
                trailblazer.update(t_sec, state.positionEnu.x, state.positionEnu.y)
            }
        }

        outputWriter.close()
        mlEstimator?.close()
        println("Saved trajectory to ${outputFile.name}")

        // --- Phase 4: Map Matching Post-Processing ---
        if (graphCsvPath.isNotEmpty() && !simulateTrailblaze) {
            val graphFile = File(graphCsvPath)
            if (graphFile.exists()) {
                println("\n--- Map Matching ---")
                val graph = CsvGraph(graphCsvPath)
                val matcher = HmmMapMatcher(graph)

                val subsampled = ekfObservations.filterIndexed { i, _ -> i % 50 == 0 || i == ekfObservations.size - 1 }
                println("Running Viterbi on ${subsampled.size} observations...")
                val matchResults = matcher.match(subsampled)
                writeMatchResults(matchResults, outputFile)
            } else {
                println("WARNING: Graph CSV not found at $graphCsvPath")
            }
        }
        
        // --- Phase 5: Trailblaze Mode Post-Processing ---
        if (simulateTrailblaze) {
            println("\n--- Trailblaze Matching ---")
            // To evaluate, we tell the trailblazer to stop recording and start retracing
            trailblazer.startRetracing()
            
            // Retrace the entire drive against the graph it just built
            val subsampled = ekfObservations.filterIndexed { i, _ -> i % 50 == 0 || i == ekfObservations.size - 1 }
            
            println("Running Viterbi retracing on ${subsampled.size} observations...")
            val matchResults = trailblazer.batchRetrace(subsampled)
            writeMatchResults(matchResults, outputFile)
        }
    }

    private fun writeMatchResults(matchResults: List<HmmMapMatcher.MatchResult>, outputFile: File) {
        if (matchResults.isNotEmpty()) {
            val matchedFile = File(outputFile.parent, outputFile.nameWithoutExtension + "_matched.csv")
            val matchWriter = matchedFile.bufferedWriter()
            matchWriter.write("timestamp_s,snapped_east,snapped_north,edge_id,dist_to_edge\n")
            for (r in matchResults) {
                matchWriter.write(String.format("%.3f,%.3f,%.3f,%d,%.3f\n",
                    r.timestampSec, r.snappedEast, r.snappedNorth, r.matchedEdgeId, r.distanceToEdge))
            }
            matchWriter.close()
            println("Map matching complete: ${matchResults.size} points matched.")
            println("Saved matched trajectory to ${matchedFile.name}")
            val avgDist = matchResults.map { it.distanceToEdge }.average()
            println("Average distance to road: %.1f m".format(avgDist))
        } else {
            println("Map matching produced no results.")
        }
    }
}
