package com.example.recon

import java.nio.ByteBuffer

/**
 * JNI surface of the native reconstruction core (librecon.so).
 *
 * Every function is a thin, allocation-free bridge into the C++ engine; the
 * handle is created once per GL context and owned by the GL renderer.
 */
object NativeRecon {

    init {
        System.loadLibrary("recon")
    }

    external fun create(): Long
    external fun destroy(handle: Long)

    external fun glInit(handle: Long): Boolean
    external fun glShutdown(handle: Long)

    external fun submitFrame(
        handle: Long,
        y: ByteBuffer, yRowStride: Int, yPixelStride: Int,
        u: ByteBuffer, v: ByteBuffer, uvRowStride: Int, uvPixelStride: Int,
        width: Int, height: Int, timestampNs: Long,
        qx: Float, qy: Float, qz: Float, qw: Float,
        tx: Float, ty: Float, tz: Float,
        fx: Float, fy: Float, cx: Float, cy: Float,
        tracking: Boolean,
        depth: ByteBuffer?, depthRowStride: Int, depthWidth: Int, depthHeight: Int,
        depthTimestampNs: Long, depthApiActive: Boolean,
        confidence: ByteBuffer?, confidenceRowStride: Int, confidencePixelStride: Int,
        confidenceWidth: Int, confidenceHeight: Int,
        depthInfo: FloatArray,
        smoothDepth: ByteBuffer?, smoothRowStride: Int,
        smoothWidth: Int, smoothHeight: Int
    )

    external fun render(
        handle: Long,
        cameraTexture: Int,
        viewMatrix: FloatArray,
        projectionMatrix: FloatArray,
        backgroundUv: FloatArray,
        width: Int,
        height: Int,
        mode: Int,
        anchors: FloatArray
    ): Boolean

    /**
     * Map position under the screen centre for this camera [view], or [fallback]
     * metres ahead when no model is there (0 = return false instead).
     */
    external fun pickCenter(handle: Long, view: FloatArray, fallback: Float, out: FloatArray): Boolean

    external fun getStats(handle: Long, floats: FloatArray, ints: IntArray)
    /** true selects the Tango core; switching clears the current scan. */
    external fun setClassicCore(handle: Long, classic: Boolean)

    /** Fills [out] with centre xyz, width, depth, height (metres) and yaw (radians). */
    external fun modelBounds(handle: Long, out: FloatArray): Boolean
    external fun setScanning(handle: Long, scanning: Boolean)
    external fun reset(handle: Long)
    external fun exportMesh(handle: Long, path: String, format: String): Boolean
    external fun depthPreview(handle: Long, depthOut: IntArray, confidenceOut: IntArray)
    external fun hasMesh(handle: Long): Boolean
    external fun getDiagnostics(handle: Long): String

    /**
     * Runs the deterministic synthetic-scene mesh test in native code and
     * returns its multi-line report. Static in the native sense: it builds its
     * own reconstruction instances, so no handle is needed and the live scan is
     * untouched. Call it from a background thread.
     */
    external fun runMeshSelfTest(): String
}
