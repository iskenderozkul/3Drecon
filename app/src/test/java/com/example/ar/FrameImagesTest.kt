package com.example.ar

import org.junit.Assert.assertEquals
import org.junit.Assert.assertSame
import org.junit.Test

class FrameImagesTest {
    private class Buffer(private val failOnClose: Boolean = false) : AutoCloseable {
        var closes = 0
            private set

        override fun close() {
            closes++
            check(!failOnClose) { "Already reclaimed" }
        }
    }

    @Test
    fun allDepthCombinationsKeepOnlyCompleteRawPairsOrUseSmoothAlone() {
        for (mask in 0..7) {
            val camera = Buffer()
            val raw = if (mask and 1 != 0) Buffer() else null
            val confidence = if (mask and 2 != 0) Buffer() else null
            val smooth = if (mask and 4 != 0) Buffer() else null
            val acquired = listOfNotNull(camera, raw, confidence, smooth)
            var submissions = 0
            withFrameImages(camera, raw, confidence, smooth) { depth, conf, auxiliary ->
                submissions++
                val paired = mask == 3 || mask == 7
                assertSame(if (paired) raw else smooth, depth)
                assertSame(if (paired) confidence else null, conf)
                assertSame(if (paired) smooth else null, auxiliary)
                listOfNotNull(camera, depth, conf, auxiliary).forEach { assertEquals(0, it.closes) }
            }
            assertEquals(1, submissions)
            acquired.forEach { assertEquals(1, it.closes) }
        }
    }

    @Test
    fun failedSubmissionReleasesAllBuffersEvenWhenOneCloseFails() {
        val camera = Buffer()
        val raw = Buffer(failOnClose = true)
        val confidence = Buffer()
        val smooth = Buffer()
        val failure = IllegalStateException("Submission failed")
        val result = runCatching {
            withFrameImages(camera, raw, confidence, smooth) { _, _, _ -> throw failure }
        }
        assertSame(failure, result.exceptionOrNull())
        listOf(camera, raw, confidence, smooth).forEach { assertEquals(1, it.closes) }
    }
}
