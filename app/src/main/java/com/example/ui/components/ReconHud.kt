package com.example.ui.components

import androidx.compose.foundation.background
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.layout.statusBarsPadding
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.shape.CircleShape
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.filled.Tune
import androidx.compose.material3.Icon
import androidx.compose.material3.IconButton
import androidx.compose.material3.Surface
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.platform.testTag
import androidx.compose.ui.semantics.LiveRegionMode
import androidx.compose.ui.semantics.liveRegion
import androidx.compose.ui.semantics.semantics
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import com.example.recon.HintLevel
import com.example.recon.ReconMetrics
import com.example.recon.ScanHint
import com.example.ui.theme.AmberAccent
import com.example.ui.theme.DarkSurface
import com.example.ui.theme.EmeraldSuccess
import com.example.ui.theme.RoseError
import com.example.ui.theme.TextPrimary
import com.example.ui.theme.TextSecondary

/** Scan state, model size so far and at most one hint. Engine numbers live in the details sheet. */
@Composable
fun ReconHud(
    metrics: ReconMetrics,
    hint: ScanHint?,
    onOpenDetails: () -> Unit,
    modifier: Modifier = Modifier
) {
    Column(
        modifier = modifier
            .fillMaxWidth()
            .statusBarsPadding()
            .padding(horizontal = 16.dp, vertical = 8.dp),
        horizontalAlignment = Alignment.CenterHorizontally
    ) {
        Row(modifier = Modifier.fillMaxWidth(), verticalAlignment = Alignment.CenterVertically) {
            Surface(shape = RoundedCornerShape(24.dp), color = DarkSurface.copy(alpha = 0.88f)) {
                Row(
                    modifier = Modifier.padding(horizontal = 16.dp, vertical = 12.dp),
                    verticalAlignment = Alignment.CenterVertically
                ) {
                    val (label, color) = when {
                        !metrics.tracking -> "Konum aranıyor" to RoseError
                        metrics.scanning -> "Taranıyor" to EmeraldSuccess
                        else -> "Duraklatıldı" to AmberAccent
                    }
                    Box(Modifier.size(10.dp).clip(CircleShape).background(color))
                    Spacer(Modifier.width(10.dp))
                    Text(label, color = TextPrimary, fontSize = 15.sp, fontWeight = FontWeight.SemiBold)
                    if (metrics.triangles > 0) {
                        Spacer(Modifier.width(10.dp))
                        Text(compactCount(metrics.triangles), color = TextSecondary, fontSize = 14.sp)
                    }
                }
            }
            Spacer(Modifier.weight(1f))
            Surface(shape = CircleShape, color = DarkSurface.copy(alpha = 0.88f)) {
                IconButton(onClick = onOpenDetails, modifier = Modifier.testTag("details_button")) {
                    Icon(Icons.Default.Tune, contentDescription = "Görünüm ve ayrıntılar", tint = TextPrimary)
                }
            }
        }

        if (hint != null) {
            Spacer(Modifier.height(12.dp))
            val warning = hint.level == HintLevel.WARNING
            Surface(
                shape = RoundedCornerShape(16.dp),
                color = if (warning) AmberAccent else DarkSurface.copy(alpha = 0.88f)
            ) {
                Text(
                    text = hint.text,
                    color = if (warning) DarkSurface else TextPrimary,
                    fontSize = 15.sp,
                    fontWeight = FontWeight.Medium,
                    modifier = Modifier
                        .padding(horizontal = 16.dp, vertical = 10.dp)
                        .semantics { liveRegion = LiveRegionMode.Polite }
                )
            }
        }
    }
}

internal fun compactCount(triangles: Int): String =
    if (triangles < 1000) "$triangles üçgen" else "${triangles / 1000} bin üçgen"
