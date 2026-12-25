package com.example.recon

/** Why ARCore cannot follow the camera right now; mirrors TrackingFailureReason. */
enum class TrackingIssue { NONE, STARTING, TOO_FAST, TOO_DARK, NO_TEXTURE, CAMERA_BUSY }

enum class HintLevel { INFO, WARNING }

data class ScanHint(val text: String, val level: HintLevel)

/** The one sentence that helps most right now, or null when the scan is going well. */
fun scanHint(metrics: ReconMetrics): ScanHint? = when {
    metrics.interruption != ScanInterruption.NONE -> null
    !metrics.tracking -> when (metrics.trackingIssue) {
        TrackingIssue.TOO_FAST -> ScanHint("Çok hızlı. Telefonu bir an sabit tut", HintLevel.WARNING)
        TrackingIssue.TOO_DARK -> ScanHint("Ortam karanlık. Işığı aç", HintLevel.WARNING)
        TrackingIssue.NO_TEXTURE -> ScanHint("Düz yüzey. Eşyalı bir tarafa doğrult", HintLevel.WARNING)
        TrackingIssue.CAMERA_BUSY -> ScanHint("Kamerayı başka bir uygulama kullanıyor", HintLevel.WARNING)
        else -> ScanHint("Başlatılıyor. Telefonu yavaşça sağa sola gezdir", HintLevel.INFO)
    }
    metrics.volumeFull -> ScanHint("Bellek doldu. Modeli kaydedip yeni tarama başlat", HintLevel.WARNING)
    !metrics.scanning -> null
    metrics.triangles == 0 -> ScanHint("Telefonu yana doğru gezdir, yüzeyler belirecek", HintLevel.INFO)
    metrics.speed > 1.4f || metrics.turnRate > 1.8f -> ScanHint("Biraz yavaşla", HintLevel.WARNING)
    else -> null
}
