package com.example.ar

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertSame
import org.junit.Assert.assertTrue
import org.junit.Test
import java.util.concurrent.CountDownLatch
import java.util.concurrent.FutureTask
import java.util.concurrent.TimeUnit

class NativeSessionTest {
    @Test
    fun releaseDuringExportDefersDestructionAndRejectsOtherWriters() {
        val destroyed = mutableListOf<Long>()
        val session = NativeSession(42L) { destroyed.add(it) }
        val entered = CountDownLatch(1)
        val finish = CountDownLatch(1)
        val task = FutureTask {
            session.export { handle ->
                entered.countDown()
                assertTrue(finish.await(5, TimeUnit.SECONDS))
                assertEquals(42L, handle)
                true
            }
        }
        Thread(task).start()
        try {
            assertTrue(entered.await(5, TimeUnit.SECONDS))
            assertFalse(session.export { error("Concurrent writer") })
            session.release()
            session.release()
            assertTrue(destroyed.isEmpty())
        } finally {
            finish.countDown()
        }
        assertTrue(task.get(5, TimeUnit.SECONDS))
        session.release()
        assertEquals(listOf(42L), destroyed)
        assertFalse(session.export { error("Released handle") })
    }

    @Test
    fun failedExportAllowsRetryAndReleaseIsIdempotent() {
        var destroys = 0
        val session = NativeSession(1L) { destroys++ }
        val failure = IllegalStateException("Write failed")
        assertSame(failure, runCatching { session.export { throw failure } }.exceptionOrNull())
        assertFalse(session.export { false })
        assertTrue(session.export { true })
        session.release()
        session.release()
        assertEquals(1, destroys)
        assertFalse(session.export { error("Released handle") })
    }
}
