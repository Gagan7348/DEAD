package ps168.engine.ekf

import ai.onnxruntime.OnnxTensor
import ai.onnxruntime.OrtEnvironment
import ai.onnxruntime.OrtSession
import ps168.engine.contracts.Vec3
import java.io.File

/**
 * Rung 4: ML Velocity Estimator.
 * Loads a PyTorch-exported ONNX model that predicts speed from a window of IMU data.
 */
class MlVelocityEstimator(modelPath: String) {
    private val windowSize = 20
    private val imuBuffer = ArrayDeque<Vec3>()
    private val gyroBuffer = ArrayDeque<Vec3>()
    
    private val env: OrtEnvironment?
    private val session: OrtSession?
    private val isModelLoaded: Boolean

    init {
        var loaded = false
        var tEnv: OrtEnvironment? = null
        var tSession: OrtSession? = null
        
        try {
            val file = File(modelPath)
            if (file.exists()) {
                tEnv = OrtEnvironment.getEnvironment()
                tSession = tEnv.createSession(file.absolutePath, OrtSession.SessionOptions())
                loaded = true
                println("ONNX model loaded successfully: ${file.name}")
            } else {
                println("WARNING: ONNX model not found at $modelPath")
            }
        } catch (e: Exception) {
            println("ERROR loading ONNX model: ${e.message}")
        }
        
        env = tEnv
        session = tSession
        isModelLoaded = loaded
    }

    /**
     * Adds the latest IMU sample to the rolling window.
     * @param accelBody filtered accelerometer in body frame
     * @param gyroBody filtered gyroscope in body frame
     * @return The estimated speed (m/s) if the buffer is full, else null.
     */
    fun estimateSpeed(accelBody: Vec3, gyroBody: Vec3): Double? {
        if (!isModelLoaded) return null
        
        if (imuBuffer.size >= windowSize) {
            imuBuffer.removeFirst()
            gyroBuffer.removeFirst()
        }
        imuBuffer.addLast(accelBody)
        gyroBuffer.addLast(gyroBody)

        if (imuBuffer.size < windowSize) return null

        // Prepare the tensor [Batch=1, Seq=20, Channels=6]
        // But our Python model takes [Batch=1, Channels=6, Seq=20]?
        // Wait, the Python model is:
        // x.permute(0, 2, 1) converts (Batch, Seq, Channels) to (Batch, Channels, Seq) internally.
        // So we feed it [1, 20, 6]
        
        val inputArray = Array(1) { Array(20) { FloatArray(6) } }
        for (i in 0 until 20) {
            inputArray[0][i][0] = imuBuffer[i].x.toFloat()
            inputArray[0][i][1] = imuBuffer[i].y.toFloat()
            inputArray[0][i][2] = imuBuffer[i].z.toFloat()
            inputArray[0][i][3] = gyroBuffer[i].x.toFloat()
            inputArray[0][i][4] = gyroBuffer[i].y.toFloat()
            inputArray[0][i][5] = gyroBuffer[i].z.toFloat()
        }

        try {
            val inputTensor = OnnxTensor.createTensor(env!!, inputArray)
            val inputs = mapOf("imu_window" to inputTensor)
            val results = session!!.run(inputs)
            
            val output = results[0].value as Array<FloatArray>
            val predictedSpeed = output[0][0].toDouble()
            
            inputTensor.close()
            results.close()
            
            return predictedSpeed
        } catch (e: Exception) {
            println("ONNX inference failed: ${e.message}")
            return null
        }
    }
    
    fun close() {
        if (isModelLoaded) {
            session?.close()
            env?.close()
        }
    }
}
