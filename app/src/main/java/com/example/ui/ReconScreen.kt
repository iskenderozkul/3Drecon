package com.example.ui

import android.content.Context
import androidx.activity.compose.BackHandler
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.material3.AlertDialog
import androidx.compose.material3.ExperimentalMaterial3Api
import androidx.compose.material3.Surface
import androidx.compose.material3.Text
import androidx.compose.material3.TextButton
import androidx.compose.material3.rememberModalBottomSheetState
import androidx.compose.runtime.Composable
import androidx.compose.runtime.DisposableEffect
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.rememberUpdatedState
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import androidx.compose.ui.viewinterop.AndroidView
import androidx.lifecycle.Lifecycle
import androidx.lifecycle.LifecycleEventObserver
import androidx.lifecycle.compose.LocalLifecycleOwner
import com.example.ar.ReconGlRenderer
import com.example.ar.ReconSurfaceView
import com.example.recon.ModelSize
import com.example.recon.ReconAnchor
import com.example.recon.ReconMetrics
import com.example.recon.RenderMode
import com.example.recon.ScanInterruption
import com.example.recon.ScanLog
import com.example.recon.scanHint
import com.example.ui.components.AnchorListSheet
import com.example.ui.components.DetailsSheet
import com.example.ui.components.ExportMeshSheet
import com.example.ui.components.ReconControlBar
import com.example.ui.components.ReconHud
import com.example.ui.components.ViewerOverlay
import com.example.ui.theme.DarkSurface
import com.example.ui.theme.RoseError
import com.example.ui.theme.TextSecondary
import kotlinx.coroutines.delay

private fun phaseName(phase: Int): String = when (phase) {
    1 -> "prepare"
    2 -> "fuse"
    3 -> "feed"
    4 -> "integrate"
    5 -> "mesh"
    6 -> "remesh"
    else -> "idle"
}

@OptIn(ExperimentalMaterial3Api::class)
@Composable
fun ReconScreen(scanLog: ScanLog, simulatedSource: ReconGlRenderer.FrameSource? = null) {
    val context = LocalContext.current
    val lifecycleOwner = LocalLifecycleOwner.current

    val surfaceView = remember(context) {
        ReconSurfaceView(context).apply { simulatedSource?.let(::useSimulatedSource) }
    }

    var metrics by remember { mutableStateOf(ReconMetrics(scanning = true)) }
    var anchors by remember { mutableStateOf<List<ReconAnchor>>(emptyList()) }
    val settings = remember(context) { context.getSharedPreferences("scanner", Context.MODE_PRIVATE) }
    var renderMode by remember {
        val saved = settings.getString("render_mode", null)
        val mode = RenderMode.entries.firstOrNull { it.name == saved } ?: RenderMode.LINES
        surfaceView.setRenderMode(mode)
        mutableStateOf(mode)
    }
    var showExportSheet by remember { mutableStateOf(false) }
    var showAnchorSheet by remember { mutableStateOf(false) }
    var showDetails by remember { mutableStateOf(false) }
    var confirmReset by remember { mutableStateOf(false) }
    var classicCore by remember { mutableStateOf(false) }
    var modelSize by remember { mutableStateOf<ModelSize?>(null) }
    val previewNeeded by rememberUpdatedState(showDetails)
    var errorMessage by remember { mutableStateOf<String?>(null) }
    var notice by remember { mutableStateOf<String?>(null) }

    // Anchor failures are transient guidance, unlike the persistent error card.
    LaunchedEffect(notice) {
        if (notice != null) {
            delay(4000)
            notice = null
        }
    }

    var savedAfterInterruption by remember(metrics.interruption) { mutableStateOf(false) }
    val anchorSheetState = rememberModalBottomSheetState(skipPartiallyExpanded = true)

    DisposableEffect(lifecycleOwner, surfaceView) {
        val observer = LifecycleEventObserver { _, event ->
            when (event) {
                Lifecycle.Event.ON_RESUME -> surfaceView.onResumeSession()
                Lifecycle.Event.ON_PAUSE -> surfaceView.onPauseSession()
                else -> Unit
            }
        }
        lifecycleOwner.lifecycle.addObserver(observer)
        onDispose {
            lifecycleOwner.lifecycle.removeObserver(observer)
            surfaceView.release()
        }
    }

    LaunchedEffect(surfaceView) {
        var lastFrameCount = -1
        var lastProgressAt = System.currentTimeMillis()
        while (true) {
            metrics = surfaceView.snapshotMetrics(withPreview = previewNeeded)
            anchors = surfaceView.anchors()
            scanLog.log(
                "t fps=${"%.1f".format(metrics.fps)} ms=${"%.0f".format(metrics.processMs)} " +
                    "kf=${metrics.keyframes} tris=${metrics.triangles} " +
                    "blocks=${metrics.blocks} src=${metrics.depthSource} " +
                    "frames=${metrics.framesProcessed} phase=${phaseName(metrics.phase)} " +
                    "tracking=${metrics.tracking} scanning=${metrics.scanning}"
            )
            // A frozen worker used to look like a crash: frames stop advancing
            // while the UI keeps running. Name the stage explicitly so the
            // session log shows where the native side is stuck.
            if (metrics.framesProcessed != lastFrameCount) {
                lastFrameCount = metrics.framesProcessed
                lastProgressAt = System.currentTimeMillis()
            } else if (metrics.tracking && metrics.scanning &&
                System.currentTimeMillis() - lastProgressAt > 6000
            ) {
                scanLog.log(
                    "stall frames=${metrics.framesProcessed} phase=${phaseName(metrics.phase)}"
                )
                lastProgressAt = System.currentTimeMillis()
            }
            scanLog.logBlock(surfaceView.drainDiagnostics())
            delay(500)
        }
    }

    Box(modifier = Modifier.fillMaxSize()) {
        AndroidView(
            factory = {
                surfaceView.apply {
                    onError = { message ->
                        errorMessage = message
                        scanLog.log("error=$message")
                    }
                    onAnchorFailure = { message ->
                        notice = message
                        scanLog.log("anchor_failed=$message")
                    }
                }
            },
            modifier = Modifier.fillMaxSize()
        )

        val viewing = modelSize
        val closeViewer = {
            surfaceView.closeViewer()
            modelSize = null
        }
        BackHandler(enabled = viewing != null, onBack = closeViewer)
        if (viewing != null) {
            ViewerOverlay(size = viewing, onClose = closeViewer, onExport = { showExportSheet = true })
        } else {
            ReconHud(
                metrics = metrics,
                hint = if (errorMessage == null) scanHint(metrics) else null,
                onOpenDetails = { showDetails = true },
                modifier = Modifier.align(Alignment.TopCenter)
            )
        }

        errorMessage?.let { message ->
            Surface(
                modifier = Modifier
                    .align(Alignment.Center)
                    .padding(24.dp),
                shape = RoundedCornerShape(16.dp),
                color = DarkSurface.copy(alpha = 0.95f)
            ) {
                Text(
                    text = message,
                    color = RoseError,
                    fontSize = 15.sp,
                    modifier = Modifier.padding(16.dp)
                )
            }
        }

        notice?.let { message ->
            Surface(
                modifier = Modifier
                    .align(Alignment.TopCenter)
                    .padding(top = 148.dp, start = 24.dp, end = 24.dp),
                shape = RoundedCornerShape(12.dp),
                color = DarkSurface.copy(alpha = 0.92f)
            ) {
                Text(
                    text = message,
                    color = TextSecondary,
                    fontSize = 14.sp,
                    modifier = Modifier.padding(horizontal = 14.dp, vertical = 10.dp)
                )
            }
        }

        if (viewing == null) ReconControlBar(
            isScanning = metrics.scanning,
            hasModel = metrics.triangles > 0,
            onToggleScan = {
                val next = !surfaceView.isScanning()
                surfaceView.setScanning(next)
                metrics = metrics.copy(scanning = next)
            },
            onReset = { confirmReset = true },
            onAddAnchor = { surfaceView.addAnchor() },
            onOpenViewer = { modelSize = surfaceView.openViewer() },
            onOpenExport = { showExportSheet = true },
            modifier = Modifier.align(Alignment.BottomCenter)
        )

        if (confirmReset) {
            AlertDialog(
                onDismissRequest = { confirmReset = false },
                title = { Text("Tarama silinsin mi?") },
                text = { Text("Kaydedilmemiş model geri getirilemez.") },
                confirmButton = {
                    TextButton(onClick = {
                        confirmReset = false
                        surfaceView.resetReconstruction()
                        surfaceView.setScanning(true)
                        metrics = metrics.copy(scanning = true)
                    }) { Text("Sil ve yeniden başla", color = RoseError) }
                },
                dismissButton = {
                    TextButton(onClick = { confirmReset = false }) { Text("Vazgeç") }
                }
            )
        }

        if (showDetails) {
            DetailsSheet(
                metrics = metrics,
                renderMode = renderMode,
                onSelectRenderMode = { mode ->
                    renderMode = mode
                    surfaceView.setRenderMode(mode)
                    settings.edit().putString("render_mode", mode.name).apply()
                },
                classicCore = classicCore,
                onSelectClassicCore = { value ->
                    classicCore = value
                    surfaceView.setClassicCore(value)
                    scanLog.log("core=${if (value) "classic" else "fast"}")
                },
                anchorCount = anchors.size,
                onOpenAnchors = {
                    showDetails = false
                    showAnchorSheet = true
                },
                onShareLog = {
                    scanLog.currentFile()?.let { ScanLog.shareSessionLog(context, it) }
                },
                onDismiss = { showDetails = false }
            )
        }

        if (metrics.interruption != ScanInterruption.NONE && !showExportSheet && !showAnchorSheet &&
            modelSize == null
        ) {
            AlertDialog(
                onDismissRequest = {},
                title = { Text("Tarama duraklatıldı") },
                text = {
                    val reason = when (metrics.interruption) {
                        ScanInterruption.RELOCALIZED -> "Kamera konumu aniden değişti."
                        else -> "Tarama motoru yanıt vermedi. Yeni taramada yedek motor kullanılacak."
                    }
                    val action = if (savedAfterInterruption) {
                        "Tarama dosyaya kaydedildi."
                    } else {
                        "Yeni tarama başlatınca mevcut model silinecek."
                    }
                    Text("$reason $action")
                },
                confirmButton = {
                    TextButton(onClick = {
                        if (savedAfterInterruption) surfaceView.resetReconstruction()
                        else showExportSheet = true
                    }) {
                        Text(if (savedAfterInterruption) "Yeni tarama" else "Modeli kaydet")
                    }
                },
                dismissButton = {
                    TextButton(onClick = {
                        if (savedAfterInterruption) showExportSheet = true
                        else surfaceView.resetReconstruction()
                    }) {
                        Text(if (savedAfterInterruption) "Tekrar kaydet" else "Kaydetmeden sıfırla")
                    }
                }
            )
        }

        if (showExportSheet) {
            ExportMeshSheet(
                triangleCount = metrics.triangles,
                vertexCount = metrics.vertices,
                onDismiss = { showExportSheet = false },
                onExport = { format ->
                    val interrupted = metrics.interruption != ScanInterruption.NONE
                    surfaceView.exportMesh(format)?.also {
                        if (interrupted) savedAfterInterruption = true
                    }
                }
            )
        }

        if (showAnchorSheet) {
            AnchorListSheet(
                sheetState = anchorSheetState,
                anchors = anchors,
                onDismiss = { showAnchorSheet = false },
                onRemoveAnchor = { id ->
                    surfaceView.removeAnchor(id)
                    anchors = anchors.filterNot { it.id == id }
                }
            )
        }
    }
}
