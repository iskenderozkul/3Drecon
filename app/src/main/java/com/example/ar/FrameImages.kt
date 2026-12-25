package com.example.ar

/** Keeps each acquired buffer alive through submission, including a smooth-only fallback. */
internal inline fun <T : AutoCloseable> withFrameImages(
    camera: T,
    raw: T?,
    confidence: T?,
    smooth: T?,
    submit: (depth: T?, confidence: T?, smooth: T?) -> Unit
) {
    try {
        if (raw != null && confidence != null) {
            submit(raw, confidence, smooth)
        } else {
            submit(smooth, null, null)
        }
    } finally {
        // A buffer already reclaimed by ARCore must not prevent the others from closing.
        runCatching { camera.close() }
        runCatching { raw?.close() }
        runCatching { confidence?.close() }
        runCatching { smooth?.close() }
    }
}
