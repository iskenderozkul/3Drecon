package com.example.ar

import android.opengl.Matrix
import kotlin.math.cos
import kotlin.math.sin
import kotlin.math.tan

/** Touch-driven camera of the model viewer. Written by the UI thread, read by GL. */
internal class OrbitCamera {
    private var yaw = 0f
    private var pitch = 0f
    private var distance = 5f
    private var fitDistance = 5f
    private val target = FloatArray(3)

    /** Frames the whole model, seen slightly from above. [bounds] as in NativeRecon.modelBounds. */
    @Synchronized
    fun frame(bounds: FloatArray) {
        bounds.copyInto(target, 0, 0, 3)
        val size = maxOf(bounds[3], bounds[4], bounds[5]).coerceAtLeast(0.2f)
        fitDistance = size * 1.9f
        distance = fitDistance
        yaw = Math.toDegrees(bounds[6].toDouble()).toFloat() + 35f
        pitch = 38f
    }

    @Synchronized
    fun rotate(dxDegrees: Float, dyDegrees: Float) {
        yaw = (yaw - dxDegrees) % 360f
        pitch = (pitch + dyDegrees).coerceIn(-85f, 89f)
    }

    @Synchronized
    fun zoom(factor: Float) {
        if (!factor.isFinite() || factor <= 0f) return
        distance = (distance / factor).coerceIn(fitDistance * 0.08f, fitDistance * 3f)
    }

    /** Moves the target in the screen plane; arguments are fractions of the view height. */
    @Synchronized
    fun pan(dx: Float, dy: Float) {
        val scale = 2f * distance * tan(Math.toRadians(FOV / 2.0)).toFloat()
        val y = Math.toRadians(yaw.toDouble()).toFloat()
        val p = Math.toRadians(pitch.toDouble()).toFloat()
        val right = floatArrayOf(cos(y), 0f, -sin(y))
        val up = floatArrayOf(-sin(p) * sin(y), cos(p), -sin(p) * cos(y))
        for (i in 0..2) target[i] += (-dx * right[i] + dy * up[i]) * scale
    }

    @Synchronized
    fun matrices(aspect: Float, view: FloatArray, projection: FloatArray) {
        val y = Math.toRadians(yaw.toDouble()).toFloat()
        val p = Math.toRadians(pitch.toDouble()).toFloat()
        Matrix.setLookAtM(
            view, 0,
            target[0] + distance * cos(p) * sin(y),
            target[1] + distance * sin(p),
            target[2] + distance * cos(p) * cos(y),
            target[0], target[1], target[2], 0f, 1f, 0f
        )
        // A tall phone screen is narrow, so the horizontal angle must fit too.
        val fov = if (aspect < 1f) {
            Math.toDegrees(2 * Math.atan(tan(Math.toRadians(FOV / 2.0)) / aspect.coerceAtLeast(0.4f)))
        } else FOV
        Matrix.perspectiveM(projection, 0, fov.toFloat(), aspect, distance * 0.02f, distance * 10f)
    }

    private companion object {
        const val FOV = 45.0
    }
}
