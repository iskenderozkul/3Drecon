package com.example.recon

import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test

class ScanHintTest {
    private val good = ReconMetrics(
        tracking = true, scanning = true, triangles = 5000, trackingIssue = TrackingIssue.NONE
    )

    @Test
    fun `a healthy scan stays quiet`() = assertNull(scanHint(good))

    @Test
    fun `a paused scan stays quiet even when the phone is swung around`() =
        assertNull(scanHint(good.copy(scanning = false, speed = 3f)))

    @Test
    fun `fast movement and fast turning both ask to slow down`() {
        assertEquals("Biraz yavaşla", scanHint(good.copy(speed = 2f))?.text)
        assertEquals("Biraz yavaşla", scanHint(good.copy(turnRate = 2.5f))?.text)
    }

    @Test
    fun `lost tracking explains the reason before anything else`() {
        val lost = good.copy(tracking = false, volumeFull = true, trackingIssue = TrackingIssue.TOO_DARK)
        assertTrue(scanHint(lost)!!.text.contains("karanlık"))
        assertEquals(HintLevel.INFO, scanHint(lost.copy(trackingIssue = TrackingIssue.STARTING))?.level)
    }

    @Test
    fun `a full volume is reported`() =
        assertTrue(scanHint(good.copy(volumeFull = true))!!.text.startsWith("Bellek doldu"))

    @Test
    fun `an interruption is left to its dialog`() =
        assertNull(scanHint(good.copy(tracking = false, interruption = ScanInterruption.RELOCALIZED)))
}
