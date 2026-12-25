package com.example.debug

import android.opengl.Matrix
import android.os.Bundle
import androidx.activity.ComponentActivity
import androidx.activity.compose.setContent
import android.graphics.Color
import androidx.activity.SystemBarStyle
import androidx.activity.enableEdgeToEdge
import com.example.ar.ReconGlRenderer
import com.example.recon.NativeRecon
import com.example.recon.ScanLog
import com.example.ui.ReconScreen
import com.example.ui.theme.Mobile3DReconTheme
import java.nio.ByteBuffer
import java.nio.ByteOrder
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sin

/** The real scanner screen fed by [SimulatedRoom] instead of ARCore. Debug builds only. */
class SimulatedScanActivity : ComponentActivity() {
    private lateinit var log: ScanLog

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        log = ScanLog(this).apply { start(); log("simulated=true") }
        enableEdgeToEdge(SystemBarStyle.dark(Color.TRANSPARENT), SystemBarStyle.dark(Color.TRANSPARENT))
        setContent { Mobile3DReconTheme { ReconScreen(log, SimulatedRoom()) } }
    }

    override fun onDestroy() {
        log.stop()
        super.onDestroy()
    }
}

private class SimulatedRoom : ReconGlRenderer.FrameSource {
    private class Solid(val lo: FloatArray, val hi: FloatArray, val rgb: IntArray)

    private val room = Solid(floatArrayOf(-2.5f, 0f, -2f), floatArrayOf(2.5f, 2.6f, 2f), intArrayOf(214, 206, 190))
    private val furniture = listOf(
        Solid(floatArrayOf(-2.4f, 0f, -0.9f), floatArrayOf(-1.6f, 0.8f, 0.9f), intArrayOf(70, 110, 160)),
        Solid(floatArrayOf(-0.5f, 0f, 1.3f), floatArrayOf(0.8f, 0.75f, 1.95f), intArrayOf(165, 115, 70)),
        Solid(floatArrayOf(0f, 0.75f, 1.6f), floatArrayOf(0.5f, 1.1f, 1.7f), intArrayOf(45, 45, 50)),
        Solid(floatArrayOf(2f, 0f, -1.6f), floatArrayOf(2.45f, 1.9f, -0.6f), intArrayOf(150, 80, 70))
    )
    private val y = direct(W * H)
    private val u = direct(W * H / 4)
    private val v = direct(W * H / 4)
    private val depth = direct(W * H * 2)
    private val info = floatArrayOf(1f, 0f, 0f, 0f, 1f, 0f, F, F, CX, CY)
    private var frame = 0

    override fun next(
        handle: Long, scanning: Boolean, aspect: Float, view: FloatArray, projection: FloatArray
    ) {
        if (scanning) ++frame
        val s = frame / 15f
        val eye = floatArrayOf(0.55f * sin(s * 0.45f), 1.45f, 0.45f * cos(s * 0.35f))
        val yaw = s * 0.42f
        val pitch = 0.42f * sin(s * 0.9f) - 0.12f
        val q = floatArrayOf(
            cos(yaw / 2) * sin(pitch / 2), sin(yaw / 2) * cos(pitch / 2),
            -sin(yaw / 2) * sin(pitch / 2), cos(yaw / 2) * cos(pitch / 2)
        )
        Matrix.setIdentityM(view, 0)
        Matrix.rotateM(view, 0, -Math.toDegrees(pitch.toDouble()).toFloat(), 1f, 0f, 0f)
        Matrix.rotateM(view, 0, -Math.toDegrees(yaw.toDouble()).toFloat(), 0f, 1f, 0f)
        Matrix.translateM(view, 0, -eye[0], -eye[1], -eye[2])
        Matrix.perspectiveM(projection, 0, 65f, aspect, 0.1f, 40f)
        if (!scanning) return

        for (py in 0 until H) for (px in 0 until W) {
            val rx = (px - CX) / F
            val ry = -(py - CY) / F
            // Camera axes to world: pitch about X, then yaw about Y.
            val cy = ry * cos(pitch) + sin(pitch)
            val cz = ry * sin(pitch) - cos(pitch)
            val dir = floatArrayOf(rx * cos(yaw) + cz * sin(yaw), cy, -rx * sin(yaw) + cz * cos(yaw))
            var solid = room
            var t = hit(room, eye, dir, inside = true)
            for (f in furniture) {
                val at = hit(f, eye, dir, inside = false)
                if (at > 0f && at < t) { t = at; solid = f }
            }
            depth.putShort((py * W + px) * 2, (t * 1000f).toInt().toShort())
            val (r, g, b) = solid.rgb
            val floor = solid === room && eye[1] + dir[1] * t < 0.02f
            val shade = if (floor) 0.6f else 1f
            y.put(py * W + px, (16 + shade * (0.257f * r + 0.504f * g + 0.098f * b)).toInt().toByte())
            if (px % 2 == 0 && py % 2 == 0) {
                val c = py / 2 * (W / 2) + px / 2
                u.put(c, (128 + shade * (-0.148f * r - 0.291f * g + 0.439f * b)).toInt().toByte())
                v.put(c, (128 + shade * (0.439f * r - 0.368f * g - 0.071f * b)).toInt().toByte())
            }
        }
        val time = 1_000_000_000L + frame * 66_000_000L
        NativeRecon.submitFrame(
            handle, y, W, 1, u, v, W / 2, 1, W, H, time,
            q[0], q[1], q[2], q[3], eye[0], eye[1], eye[2], F, F, CX, CY, true,
            depth, W * 2, W, H, time, true, null, 0, 0, 0, 0, info, null, 0, 0, 0
        )
    }

    private fun hit(s: Solid, o: FloatArray, d: FloatArray, inside: Boolean): Float {
        var near = -1e9f
        var far = 1e9f
        for (i in 0..2) {
            val k = if (abs(d[i]) < 1e-7f) 1e-7f else d[i]
            val a = (s.lo[i] - o[i]) / k
            val b = (s.hi[i] - o[i]) / k
            near = max(near, min(a, b))
            far = min(far, max(a, b))
        }
        return if (near > far) -1f else if (inside) far else near
    }

    private companion object {
        const val W = 160
        const val H = 120
        const val F = 118f
        const val CX = 79.5f
        const val CY = 59.5f
        fun direct(size: Int): ByteBuffer = ByteBuffer.allocateDirect(size).order(ByteOrder.nativeOrder())
    }
}
