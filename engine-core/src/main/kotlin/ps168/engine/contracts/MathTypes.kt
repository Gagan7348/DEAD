package ps168.engine.contracts

/**
 * 3D vector type for accelerometer, gyroscope, magnetometer, and position data.
 * Used throughout the engine — all modules must use this type, not raw arrays.
 */
data class Vec3(
    val x: Double,
    val y: Double,
    val z: Double
) {
    operator fun plus(other: Vec3) = Vec3(x + other.x, y + other.y, z + other.z)
    operator fun minus(other: Vec3) = Vec3(x - other.x, y - other.y, z - other.z)
    operator fun times(scalar: Double) = Vec3(x * scalar, y * scalar, z * scalar)
    operator fun div(scalar: Double) = Vec3(x / scalar, y / scalar, z / scalar)

    fun norm(): Double = Math.sqrt(x * x + y * y + z * z)
    fun dot(other: Vec3): Double = x * other.x + y * other.y + z * other.z
    fun cross(other: Vec3): Vec3 = Vec3(
        y * other.z - z * other.y,
        z * other.x - x * other.z,
        x * other.y - y * other.x
    )

    companion object {
        val ZERO = Vec3(0.0, 0.0, 0.0)
    }
}

/**
 * Simple matrix type for covariance and rotation matrices.
 * Row-major storage. For the EKF, the state covariance matrix will be
 * the primary use case.
 */
data class Matrix(
    val rows: Int,
    val cols: Int,
    val data: DoubleArray
) {
    init {
        require(data.size == rows * cols) {
            "Matrix data size ${data.size} does not match dimensions ${rows}x${cols}"
        }
    }

    operator fun get(row: Int, col: Int): Double = data[row * cols + col]
    operator fun set(row: Int, col: Int, value: Double) {
        data[row * cols + col] = value
    }

    companion object {
        fun identity(size: Int): Matrix {
            val data = DoubleArray(size * size)
            for (i in 0 until size) {
                data[i * size + i] = 1.0
            }
            return Matrix(size, size, data)
        }

        fun zeros(rows: Int, cols: Int): Matrix {
            return Matrix(rows, cols, DoubleArray(rows * cols))
        }
    }

    // Override equals/hashCode because of DoubleArray
    override fun equals(other: Any?): Boolean {
        if (this === other) return true
        if (other !is Matrix) return false
        return rows == other.rows && cols == other.cols && data.contentEquals(other.data)
    }

    override fun hashCode(): Int {
        var result = rows
        result = 31 * result + cols
        result = 31 * result + data.contentHashCode()
        return result
    }
}
