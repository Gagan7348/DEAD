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
import ps168.engine.outage.GnssState

// Stitch Color Palette
val PitchBlack = Color(0xFF131313)
val DarkGrey = Color(0xFF1C1B1B)
val SafetyOrange = Color(0xFFFF8C00)
val IndustrialTeal = Color(0xFF2D5A5A)
val WarningRed = Color(0xFFD32F2F)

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
            
            // Track 3D position history (limit to 100 points to prevent memory issues)
            output?.let {
                if (pathHistory.isEmpty() || pathHistory.last() != it.positionEnu) {
                    pathHistory.add(it.positionEnu)
                    if (pathHistory.size > 100) {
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

        Spacer(modifier = Modifier.height(12.dp))

        // --- 2. Alert Banner (GNSS Denied) ---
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
            Spacer(modifier = Modifier.height(12.dp))
        }

        // --- 3. 3D Path Tracker Canvas ---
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

            if (pathHistory.isNotEmpty()) {
                Canvas(modifier = Modifier.fillMaxSize().padding(16.dp)) {
                    val width = size.width
                    val height = size.height

                    // Find bounds to scale coordinates to viewport
                    val minX = pathHistory.minOf { it.x }
                    val maxX = pathHistory.maxOf { it.x }
                    val minY = pathHistory.minOf { it.y }
                    val maxY = pathHistory.maxOf { it.y }

                    val rangeX = (maxX - minX).coerceAtLeast(10.0)
                    val rangeY = (maxY - minY).coerceAtLeast(10.0)

                    val scaleX = (width / rangeX).toFloat() * 0.8f
                    val scaleY = (height / rangeY).toFloat() * 0.8f
                    val scale = scaleX.coerceAtMost(scaleY)

                    val centerX = width / 2f
                    val centerY = height / 2f

                    val avgX = pathHistory.map { it.x }.average().toFloat()
                    val avgY = pathHistory.map { it.y }.average().toFloat()

                    // Build path
                    val strokePath = Path()
                    pathHistory.forEachIndexed { index, point ->
                        val px = centerX + (point.x.toFloat() - avgX) * scale
                        val py = centerY - (point.y.toFloat() - avgY) * scale // Y goes down in Canvas

                        if (index == 0) {
                            strokePath.moveTo(px, py)
                        } else {
                            strokePath.lineTo(px, py)
                        }
                    }

                    // Draw the 3D trail
                    drawPath(
                        path = strokePath,
                        color = SafetyOrange,
                        style = Stroke(width = 3.dp.toPx())
                    )

                    // Draw start and end markers
                    val startPx = centerX + (pathHistory.first().x.toFloat() - avgX) * scale
                    val startPy = centerY - (pathHistory.first().y.toFloat() - avgY) * scale
                    drawCircle(Color.Green, radius = 6.dp.toPx(), center = Offset(startPx, startPy))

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
            
            // Canvas HUD label
            Text(
                text = "REALTIME 3D TELEMETRY MAP",
                color = IndustrialTeal.copy(alpha = 0.7f),
                fontFamily = FontFamily.Monospace,
                fontSize = 10.sp,
                modifier = Modifier
                    .align(Alignment.BottomStart)
                    .padding(8.dp)
            )
        }

        Spacer(modifier = Modifier.height(12.dp))

        // --- 4. Telemetry Data Grid ---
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
                modifier = Modifier.height(130.dp)
            ) {
                item {
                    TelemetryChip("GNSS STATUS", navOutput?.mode?.name ?: "OFFLINE", if (isOutage) WarningRed else IndustrialTeal)
                }
                item {
                    TelemetryChip("EST SPEED", if (navOutput != null) "%.2f m/s".format(engineManager.getEKFState().velocityBody.x) else "--", SafetyOrange)
                }
                item {
                    TelemetryChip("COORDS (E, N)", if (navOutput != null) "%.1f, %.1f".format(navOutput.positionEnu.x, navOutput.positionEnu.y) else "--", SafetyOrange)
                }
                item {
                    TelemetryChip("ELEVATION (Z)", if (navOutput != null) "%.2f m".format(navOutput.positionEnu.z) else "--", SafetyOrange)
                }
                item {
                    TelemetryChip("CONFIDENCE", if (navOutput != null) "%.1f%%".format(navOutput.confidence * 100) else "--", IndustrialTeal)
                }
                item {
                    TelemetryChip("MAP MATCHING", navOutput?.activeMapMode?.name ?: "OFFLINE", IndustrialTeal)
                }
            }
        }

        Spacer(modifier = Modifier.height(12.dp))

        // --- 5. Tactical Control Panel ---
        Row(
            modifier = Modifier.fillMaxWidth(),
            horizontalArrangement = Arrangement.spacedBy(12.dp)
        ) {
            var isRecording by remember { mutableStateOf(false) }
            var isRetracing by remember { mutableStateOf(false) }

            TacticalButton(
                text = if (isRecording) "STOP RECORD" else "RECORD TRAIL",
                isActive = isRecording,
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

@Composable
fun TacticalButton(text: String, isActive: Boolean, modifier: Modifier = Modifier, onClick: () -> Unit) {
    Button(
        onClick = onClick,
        colors = ButtonDefaults.buttonColors(
            containerColor = if (isActive) SafetyOrange else PitchBlack,
            contentColor = if (isActive) PitchBlack else SafetyOrange
        ),
        shape = androidx.compose.ui.graphics.RectangleShape,
        modifier = modifier
            .border(2.dp, if (isActive) SafetyOrange else IndustrialTeal)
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

