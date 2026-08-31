package ps168.app

import android.Manifest
import android.content.pm.PackageManager
import android.os.Bundle
import androidx.activity.ComponentActivity
import androidx.activity.compose.setContent
import androidx.activity.result.contract.ActivityResultContracts
import androidx.compose.animation.core.*
import androidx.compose.foundation.Canvas
import androidx.compose.foundation.background
import androidx.compose.foundation.border
import androidx.compose.foundation.layout.*
import androidx.compose.foundation.lazy.grid.GridCells
import androidx.compose.foundation.lazy.grid.LazyVerticalGrid
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.*
import androidx.compose.runtime.*
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.Path
import androidx.compose.ui.graphics.drawscope.Stroke
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.text.style.TextAlign
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import androidx.core.content.ContextCompat
import ps168.app.sensors.SensorManagerWrapper
import ps168.engine.contracts.NavOutput
import ps168.engine.contracts.Vec3
import ps168.engine.contracts.MapMode
import ps168.engine.outage.GnssState
import kotlin.math.abs
import kotlin.math.sqrt

// Stitch Color Palette
val PitchBlack = Color(0xFF131313)
val DarkGrey = Color(0xFF1C1B1B)
val SafetyOrange = Color(0xFFFF8C00)
val IndustrialTeal = Color(0xFF2D5A5A)
val WarningRed = Color(0xFFD32F2F)
val TrailblazerPurple = Color(0xFF9C27B0)
val ElevationLow = Color(0xFF4CAF50)     // Green — low elevation
val ElevationMid = Color(0xFFFFEB3B)     // Yellow — mid elevation
val ElevationHigh = Color(0xFFFF5722)    // Red — high elevation

class MainActivity : ComponentActivity() {

    private lateinit var sensorWrapper: SensorManagerWrapper
    private val engineManager = EngineManager()
    
    // Telemetry and path history state
    private val navOutputState = mutableStateOf<NavOutput?>(null)
    private val pathHistory = mutableStateListOf<Vec3>()

    private val requestPermissionLauncher = registerForActivityResult(
        ActivityResultContracts.RequestMultiplePermissions()
    ) { permissions ->
        if (permissions[Manifest.permission.ACCESS_FINE_LOCATION] == true) {
            sensorWrapper.start()
        }
    }

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        
        sensorWrapper = SensorManagerWrapper(this) { sample ->
            val output = engineManager.processSample(sample)
            navOutputState.value = output
            
            // Track 3D position history with minimum 1m distance filter
            // and increased cap to 500 for better trail visualization
            output?.let {
                val shouldAdd = if (pathHistory.isEmpty()) {
                    true
                } else {
                    val last = pathHistory.last()
                    val dx = it.positionEnu.x - last.x
                    val dy = it.positionEnu.y - last.y
                    val dz = it.positionEnu.z - last.z
                    val dist = sqrt(dx * dx + dy * dy + dz * dz)
                    dist >= 1.0 // Only add if moved at least 1 meter
                }

                if (shouldAdd) {
                    pathHistory.add(it.positionEnu)
                    if (pathHistory.size > 500) {
                        pathHistory.removeAt(0)
                    }
                }
            }
        }

        setContent {
            MaterialTheme {
                Surface(
                    modifier = Modifier.fillMaxSize(),
                    color = PitchBlack
                ) {
                    TacticalDashboard(navOutputState.value, pathHistory, engineManager)
                }
            }
        }
        
        if (ContextCompat.checkSelfPermission(this, Manifest.permission.ACCESS_FINE_LOCATION) != PackageManager.PERMISSION_GRANTED) {
            requestPermissionLauncher.launch(arrayOf(
                Manifest.permission.ACCESS_FINE_LOCATION,
                Manifest.permission.ACCESS_COARSE_LOCATION
            ))
        }
    }

    override fun onResume() {
        super.onResume()
        if (ContextCompat.checkSelfPermission(this, Manifest.permission.ACCESS_FINE_LOCATION) == PackageManager.PERMISSION_GRANTED) {
            sensorWrapper.start()
        }
    }

    override fun onPause() {
        super.onPause()
        sensorWrapper.stop()
    }

    override fun onDestroy() {
        super.onDestroy()
        sensorWrapper.stop()
    }
}

@Composable
fun TacticalDashboard(navOutput: NavOutput?, pathHistory: List<Vec3>, engineManager: EngineManager) {
    val isOutage = navOutput?.mode == ps168.engine.contracts.NavMode.DEAD_RECKONING

    // Pulsing animation for GNSS Alert Banner
    val infiniteTransition = rememberInfiniteTransition(label = "pulse")
    val alertAlpha by infiniteTransition.animateFloat(
        initialValue = 0.3f,
        targetValue = 1.0f,
        animationSpec = infiniteRepeatable(
            animation = tween(800, easing = LinearEasing),
            repeatMode = RepeatMode.Reverse
        ),
        label = "pulse"
    )

    Column(
        modifier = Modifier
            .fillMaxSize()
            .padding(16.dp)
    ) {
        // --- 1. HUD Header ---
        Row(
            modifier = Modifier
                .fillMaxWidth()
                .border(1.dp, IndustrialTeal)
                .background(DarkGrey)
                .padding(12.dp),
            horizontalArrangement = Arrangement.SpaceBetween,
            verticalAlignment = Alignment.CenterVertically
        ) {
            Column {
                Text(
                    text = "TACTICAL SUBTERRANEAN INTERFACE",
                    color = SafetyOrange,
                    fontFamily = FontFamily.Monospace,
                    fontWeight = FontWeight.Bold,
                    fontSize = 14.sp
                )
                Text(
                    text = "SYS CONFIG: EKF+ONNX-MOBILE",
                    color = Color.LightGray,
                    fontFamily = FontFamily.SansSerif,
                    fontSize = 10.sp,
                    fontWeight = FontWeight.SemiBold
                )
            }
            // Pulse dot for active telemetry
            Box(
                modifier = Modifier
                    .size(8.dp)
                    .background(if (navOutput != null) SafetyOrange else WarningRed)
            )
        }

        Spacer(modifier = Modifier.height(8.dp))

        // --- 2. MODE INDICATOR BANNER ---
        val trailState = navOutput?.trailblazeState ?: "IDLE"
        val isTrailblazeActive = trailState == "RECORDING" || trailState == "RETRACING"
        val modeColor = if (isTrailblazeActive) TrailblazerPurple else IndustrialTeal
        val modeName = if (isTrailblazeActive) "TRAILBLAZER MODE" else "CONTINUITY MODE"
        val modeSubText = when (trailState) {
            "RECORDING" -> "▶ RECORDING (${navOutput?.trailNodeCount ?: 0} nodes)"
            "RETRACING" -> "◀ RETRACING"
            else -> "STANDBY"
        }

        Box(
            modifier = Modifier
                .fillMaxWidth()
                .border(2.dp, modeColor)
                .background(modeColor.copy(alpha = 0.15f))
                .padding(horizontal = 12.dp, vertical = 6.dp)
        ) {
            Row(
                modifier = Modifier.fillMaxWidth(),
                horizontalArrangement = Arrangement.SpaceBetween,
                verticalAlignment = Alignment.CenterVertically
            ) {
                Text(
                    text = modeName,
                    color = modeColor,
                    fontFamily = FontFamily.Monospace,
                    fontWeight = FontWeight.Bold,
                    fontSize = 12.sp
                )
                Text(
                    text = modeSubText,
                    color = modeColor.copy(alpha = 0.8f),
                    fontFamily = FontFamily.Monospace,
                    fontSize = 10.sp
                )
            }
        }

        Spacer(modifier = Modifier.height(8.dp))

        // --- 3. Alert Banner (GNSS Denied) ---
        if (isOutage) {
            Box(
                modifier = Modifier
                    .fillMaxWidth()
                    .border(2.dp, WarningRed)
                    .background(WarningRed.copy(alpha = alertAlpha * 0.2f))
                    .padding(8.dp),
                contentAlignment = Alignment.Center
            ) {
                Text(
                    text = "CRITICAL: GNSS DENIED - DEAD RECKONING ACTIVE",
                    color = WarningRed,
                    fontFamily = FontFamily.Monospace,
                    fontWeight = FontWeight.Bold,
                    fontSize = 12.sp,
                    textAlign = TextAlign.Center
                )
            }
            Spacer(modifier = Modifier.height(8.dp))
        }

        // --- 4. Navigation Guidance Panel (Retrace mode only) ---
        val navText = navOutput?.navDirectionText
        if (navText != null && trailState == "RETRACING") {
            Box(
                modifier = Modifier
                    .fillMaxWidth()
                    .border(2.dp, SafetyOrange)
                    .background(SafetyOrange.copy(alpha = 0.15f))
                    .padding(10.dp),
                contentAlignment = Alignment.Center
            ) {
                Column(horizontalAlignment = Alignment.CenterHorizontally) {
                    Text(
                        text = "NAV GUIDANCE",
                        color = SafetyOrange.copy(alpha = 0.7f),
                        fontFamily = FontFamily.Monospace,
                        fontSize = 9.sp
                    )
                    Text(
                        text = navText,
                        color = SafetyOrange,
                        fontFamily = FontFamily.Monospace,
                        fontWeight = FontWeight.Bold,
                        fontSize = 16.sp,
                        textAlign = TextAlign.Center
                    )
                }
            }
            Spacer(modifier = Modifier.height(8.dp))
        }

        // --- 5. 3D Path Tracker Canvas with Elevation Color Encoding ---
        Box(
            modifier = Modifier
                .weight(1f)
                .fillMaxWidth()
                .border(1.dp, IndustrialTeal)
                .background(PitchBlack)
        ) {
            // HUD Grid Background
            Canvas(modifier = Modifier.fillMaxSize()) {
                val gridSpacing = 40.dp.toPx()
                val width = size.width
                val height = size.height

                // Draw vertical lines
                var x = 0f
                while (x < width) {
                    drawLine(IndustrialTeal.copy(alpha = 0.08f), Offset(x, 0f), Offset(x, height), strokeWidth = 1f)
                    x += gridSpacing
                }
                // Draw horizontal lines
                var y = 0f
                while (y < height) {
                    drawLine(IndustrialTeal.copy(alpha = 0.08f), Offset(0f, y), Offset(width, y), strokeWidth = 1f)
                    y += gridSpacing
                }
            }

            if (pathHistory.size >= 2) {
                Canvas(modifier = Modifier.fillMaxSize().padding(16.dp)) {
                    val width = size.width
                    val height = size.height

                    // Find bounds to scale coordinates to viewport
                    val minX = pathHistory.minOf { it.x }
                    val maxX = pathHistory.maxOf { it.x }
                    val minY = pathHistory.minOf { it.y }
                    val maxY = pathHistory.maxOf { it.y }
                    val minZ = pathHistory.minOf { it.z }
                    val maxZ = pathHistory.maxOf { it.z }

                    val rangeX = (maxX - minX).coerceAtLeast(10.0)
                    val rangeY = (maxY - minY).coerceAtLeast(10.0)
                    val rangeZ = (maxZ - minZ).coerceAtLeast(0.1) // For elevation color mapping

                    val scaleX = (width / rangeX).toFloat() * 0.8f
                    val scaleY = (height / rangeY).toFloat() * 0.8f
                    val scale = scaleX.coerceAtMost(scaleY)

                    val centerX = width / 2f
                    val centerY = height / 2f

                    val avgX = pathHistory.map { it.x }.average().toFloat()
                    val avgY = pathHistory.map { it.y }.average().toFloat()

                    // Draw segments with elevation-encoded colors
                    for (i in 1 until pathHistory.size) {
                        val prevPoint = pathHistory[i - 1]
                        val currPoint = pathHistory[i]

                        val px1 = centerX + (prevPoint.x.toFloat() - avgX) * scale
                        val py1 = centerY - (prevPoint.y.toFloat() - avgY) * scale
                        val px2 = centerX + (currPoint.x.toFloat() - avgX) * scale
                        val py2 = centerY - (currPoint.y.toFloat() - avgY) * scale

                        // Map elevation (Z) to color: green (low) → yellow (mid) → red (high)
                        val elevFraction = ((currPoint.z - minZ) / rangeZ).toFloat().coerceIn(0f, 1f)
                        val segmentColor = lerpElevationColor(elevFraction)

                        drawLine(
                            color = segmentColor,
                            start = Offset(px1, py1),
                            end = Offset(px2, py2),
                            strokeWidth = 3.dp.toPx()
                        )
                    }

                    // Draw start marker (green circle)
                    val startPx = centerX + (pathHistory.first().x.toFloat() - avgX) * scale
                    val startPy = centerY - (pathHistory.first().y.toFloat() - avgY) * scale
                    drawCircle(Color.Green, radius = 6.dp.toPx(), center = Offset(startPx, startPy))

                    // Draw current position marker (orange + white dot)
                    val currentPx = centerX + (pathHistory.last().x.toFloat() - avgX) * scale
                    val currentPy = centerY - (pathHistory.last().y.toFloat() - avgY) * scale
                    drawCircle(SafetyOrange, radius = 8.dp.toPx(), center = Offset(currentPx, currentPy))
                    drawCircle(Color.White, radius = 3.dp.toPx(), center = Offset(currentPx, currentPy))
                }
            } else {
                Text(
                    text = "AWAITING SENSOR DOCK...",
                    color = IndustrialTeal,
                    fontFamily = FontFamily.Monospace,
                    fontSize = 12.sp,
                    modifier = Modifier.align(Alignment.Center)
                )
            }
            
            // Canvas HUD labels
            Text(
                text = "REALTIME 3D TELEMETRY MAP",
                color = IndustrialTeal.copy(alpha = 0.7f),
                fontFamily = FontFamily.Monospace,
                fontSize = 10.sp,
                modifier = Modifier
                    .align(Alignment.BottomStart)
                    .padding(8.dp)
            )

            // Elevation legend
            if (pathHistory.size >= 2) {
                Row(
                    modifier = Modifier
                        .align(Alignment.TopEnd)
                        .padding(8.dp),
                    verticalAlignment = Alignment.CenterVertically
                ) {
                    Text(
                        text = "Z:",
                        color = IndustrialTeal.copy(alpha = 0.7f),
                        fontFamily = FontFamily.Monospace,
                        fontSize = 8.sp
                    )
                    Spacer(modifier = Modifier.width(2.dp))
                    Box(modifier = Modifier.size(6.dp).background(ElevationLow))
                    Text("Lo ", color = ElevationLow, fontSize = 7.sp, fontFamily = FontFamily.Monospace)
                    Box(modifier = Modifier.size(6.dp).background(ElevationMid))
                    Text("Mid ", color = ElevationMid, fontSize = 7.sp, fontFamily = FontFamily.Monospace)
                    Box(modifier = Modifier.size(6.dp).background(ElevationHigh))
                    Text("Hi", color = ElevationHigh, fontSize = 7.sp, fontFamily = FontFamily.Monospace)
                }
            }
        }

        Spacer(modifier = Modifier.height(8.dp))

        // --- 6. Telemetry Data Grid ---
        Box(
            modifier = Modifier
                .fillMaxWidth()
                .border(1.dp, IndustrialTeal)
                .background(DarkGrey)
                .padding(8.dp)
        ) {
            LazyVerticalGrid(
                columns = GridCells.Fixed(2),
                horizontalArrangement = Arrangement.spacedBy(8.dp),
                verticalArrangement = Arrangement.spacedBy(8.dp),
                modifier = Modifier.height(200.dp)
            ) {
                item {
                    TelemetryChip("GNSS STATUS", navOutput?.mode?.name ?: "OFFLINE", if (isOutage) WarningRed else IndustrialTeal)
                }
                item {
                    TelemetryChip("HEADING", if (navOutput != null) "%.0f° %s".format(
                        navOutput.headingDeg,
                        headingToCompass(navOutput.headingDeg)
                    ) else "--", SafetyOrange)
                }
                item {
                    TelemetryChip("COORDS (E, N)", if (navOutput != null) "%.1f, %.1f".format(navOutput.positionEnu.x, navOutput.positionEnu.y) else "--", SafetyOrange)
                }
                item {
                    TelemetryChip("ELEVATION (Z)", if (navOutput != null) "%.2f m".format(navOutput.positionEnu.z) else "--", SafetyOrange)
                }
                item {
                    TelemetryChip("EST SPEED", if (navOutput != null) "%.2f m/s".format(engineManager.getEKFState().velocityBody.x) else "--", SafetyOrange)
                }
                item {
                    TelemetryChip("DISTANCE", if (navOutput != null) "%.1f m".format(navOutput.distanceTraveledM) else "--", SafetyOrange)
                }
                item {
                    TelemetryChip("CONFIDENCE", if (navOutput != null) "%.1f%%".format(navOutput.confidence * 100) else "--", IndustrialTeal)
                }
                item {
                    val mapModeText = when (navOutput?.activeMapMode) {
                        MapMode.OSM -> "OSM"
                        MapMode.CONTINUITY -> "CONTINUITY"
                        MapMode.TRAILBLAZE -> "TRAILBLAZE"
                        MapMode.NONE -> "NONE"
                        null -> "OFFLINE"
                    }
                    val mapModeColor = when (navOutput?.activeMapMode) {
                        MapMode.TRAILBLAZE -> TrailblazerPurple
                        MapMode.OSM -> Color(0xFF2196F3)
                        else -> IndustrialTeal
                    }
                    TelemetryChip("MAP MODE", mapModeText, mapModeColor)
                }
            }
        }

        Spacer(modifier = Modifier.height(8.dp))

        // --- 7. Tactical Control Panel ---
        Row(
            modifier = Modifier.fillMaxWidth(),
            horizontalArrangement = Arrangement.spacedBy(12.dp)
        ) {
            var isRecording by remember { mutableStateOf(false) }
            var isRetracing by remember { mutableStateOf(false) }

            TacticalButton(
                text = if (isRecording) "STOP RECORD" else "RECORD TRAIL",
                isActive = isRecording,
                activeColor = TrailblazerPurple,
                modifier = Modifier.weight(1f)
            ) {
                isRecording = !isRecording
                if (isRecording) {
                    isRetracing = false
                    engineManager.setTrailblazeRetracing(false)
                }
                engineManager.setTrailblazeRecording(isRecording)
            }

            TacticalButton(
                text = if (isRetracing) "STOP RETRACE" else "RETRACE TRAIL",
                isActive = isRetracing,
                activeColor = SafetyOrange,
                modifier = Modifier.weight(1f)
            ) {
                isRetracing = !isRetracing
                if (isRetracing) {
                    isRecording = false
                    engineManager.setTrailblazeRecording(false)
                }
                engineManager.setTrailblazeRetracing(isRetracing)
            }
        }
    }
}

/**
 * Interpolate elevation fraction to a color: Green → Yellow → Red.
 */
fun lerpElevationColor(fraction: Float): Color {
    return when {
        fraction < 0.5f -> {
            // Green to Yellow
            val t = fraction * 2f
            Color(
                red = ElevationLow.red + t * (ElevationMid.red - ElevationLow.red),
                green = ElevationLow.green + t * (ElevationMid.green - ElevationLow.green),
                blue = ElevationLow.blue + t * (ElevationMid.blue - ElevationLow.blue),
                alpha = 1f
            )
        }
        else -> {
            // Yellow to Red
            val t = (fraction - 0.5f) * 2f
            Color(
                red = ElevationMid.red + t * (ElevationHigh.red - ElevationMid.red),
                green = ElevationMid.green + t * (ElevationHigh.green - ElevationMid.green),
                blue = ElevationMid.blue + t * (ElevationHigh.blue - ElevationMid.blue),
                alpha = 1f
            )
        }
    }
}

/**
 * Convert heading degrees to compass direction for display.
 */
fun headingToCompass(deg: Double): String {
    val normalized = ((deg % 360.0) + 360.0) % 360.0
    return when {
        normalized < 22.5 -> "N"
        normalized < 67.5 -> "NE"
        normalized < 112.5 -> "E"
        normalized < 157.5 -> "SE"
        normalized < 202.5 -> "S"
        normalized < 247.5 -> "SW"
        normalized < 292.5 -> "W"
        normalized < 337.5 -> "NW"
        else -> "N"
    }
}

@Composable
fun TacticalButton(
    text: String,
    isActive: Boolean,
    activeColor: Color = SafetyOrange,
    modifier: Modifier = Modifier,
    onClick: () -> Unit
) {
    Button(
        onClick = onClick,
        colors = ButtonDefaults.buttonColors(
            containerColor = if (isActive) activeColor else PitchBlack,
            contentColor = if (isActive) PitchBlack else activeColor
        ),
        shape = androidx.compose.ui.graphics.RectangleShape,
        modifier = modifier
            .border(2.dp, if (isActive) activeColor else IndustrialTeal)
            .height(48.dp)
    ) {
        Text(
            text = text,
            fontFamily = FontFamily.Monospace,
            fontWeight = FontWeight.Bold,
            fontSize = 11.sp
        )
    }
}

@Composable
fun TelemetryChip(label: String, value: String, color: Color) {
    Column(
        modifier = Modifier
            .border(1.dp, IndustrialTeal.copy(alpha = 0.4f))
            .background(PitchBlack)
            .padding(6.dp)
    ) {
        Text(
            text = label,
            color = IndustrialTeal,
            fontSize = 9.sp,
            fontFamily = FontFamily.Monospace,
            fontWeight = FontWeight.Bold
        )
        Text(
            text = value,
            color = color,
            fontSize = 13.sp,
            fontFamily = FontFamily.Monospace,
            fontWeight = FontWeight.Bold,
            maxLines = 1
        )
    }
}
