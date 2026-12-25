package com.example.ar

/**
 * The view stops GL before releasing the session. An IO export may still own
 * the handle, so the last owner schedules destruction without blocking the UI.
 */
internal class NativeSession(val handle: Long, private val destroy: (Long) -> Unit) {
    private var released = false
    private var exporting = false

    fun export(write: (Long) -> Boolean): Boolean {
        synchronized(this) {
            if (released || exporting) return false
            exporting = true
        }
        try {
            return write(handle)
        } finally {
            val destroyNow = synchronized(this) {
                exporting = false
                released
            }
            if (destroyNow) destroy(handle)
        }
    }

    fun release() {
        val destroyNow = synchronized(this) {
            if (released) return
            released = true
            !exporting
        }
        if (destroyNow) destroy(handle)
    }
}
