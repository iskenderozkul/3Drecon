package com.example.recon

import android.graphics.Bitmap

/**
 * Render modes handed to the native overlay shader.
 * [nativeId] must stay in sync with GLRenderer::render in gl/renderer.cpp.
 */
enum class RenderMode(val title: String, val nativeId: Int) {
    AR_OVERLAY("Kamera", 0),
    WIREFRAME("Tel kafes", 1),
    NORMALS("Yüzey yönü", 2),
    DEPTH_HEATMAP("Mesafe", 3)
}

/** Size of the scanned model in metres, aligned to its walls. */
data class ModelSize(val width: Float, val depth: Float, val height: Float)

/** World-locked AR anchor as exposed to the UI. */
data class ReconAnchor(
    val id: Long,
    val label: String,
    val x: Float,
    val y: Float,
    val z: Float
)

// Order matches Engine::Interruption in the native stats buffer.
enum class ScanInterruption { NONE, RELOCALIZED, TANGO_FAILURE }

/**
 * Live pipeline numbers pulled from the native engine. Everything here is
 * measured: frame rate and processing time from the worker thread, geometry
 * counts from the incremental Marching Cubes snapshot, previews from the actual
 * stereo depth and confidence maps.
 */
data class ReconMetrics(
    val fps: Float = 0f,
    val processMs: Float = 0f,
    val triangles: Int = 0,
    val vertices: Int = 0,
    val keyframes: Int = 0,
    val blocks: Int = 0,
    // 0 = none yet, 1 = ARCore Depth API, 2 = native MVS fallback.
    val depthSource: Int = 0,
    // Frames the worker has processed; a value that stops advancing while
    // tracking is on identifies a stalled native stage together with [phase].
    val framesProcessed: Int = 0,
    // 0 idle, 1 prepare, 2 fuse, 3 feed, 4 integrate, 5 mesh, 6 remesh.
    val phase: Int = 0,
    val tracking: Boolean = false,
    val scanning: Boolean = false,
    val interruption: ScanInterruption = ScanInterruption.NONE,
    val volumeFull: Boolean = false,
    val trackingIssue: TrackingIssue = TrackingIssue.STARTING,
    // Smoothed camera speed (m/s) and turn rate (rad/s).
    val speed: Float = 0f,
    val turnRate: Float = 0f,
    val depthPreview: Bitmap? = null,
    val confidencePreview: Bitmap? = null
)
