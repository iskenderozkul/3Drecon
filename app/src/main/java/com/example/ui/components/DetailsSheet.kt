package com.example.ui.components

import android.graphics.Bitmap
import androidx.compose.foundation.Image
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.ExperimentalLayoutApi
import androidx.compose.foundation.layout.FlowRow
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.navigationBarsPadding
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.ExperimentalMaterial3Api
import androidx.compose.material3.FilterChip
import androidx.compose.material3.ModalBottomSheet
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.Switch
import androidx.compose.material3.Text
import androidx.compose.material3.rememberModalBottomSheetState
import androidx.compose.runtime.Composable
import androidx.compose.runtime.remember
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.graphics.asImageBitmap
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.platform.testTag
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import com.example.recon.ReconMetrics
import com.example.recon.RenderMode
import com.example.ui.theme.DarkSurface
import com.example.ui.theme.TextPrimary
import com.example.ui.theme.TextSecondary

@OptIn(ExperimentalMaterial3Api::class, ExperimentalLayoutApi::class)
@Composable
fun DetailsSheet(
    metrics: ReconMetrics,
    renderMode: RenderMode,
    onSelectRenderMode: (RenderMode) -> Unit,
    classicCore: Boolean,
    onSelectClassicCore: (Boolean) -> Unit,
    anchorCount: Int,
    onOpenAnchors: () -> Unit,
    onShareLog: () -> Unit,
    onDismiss: () -> Unit
) {
    val context = LocalContext.current
    val version = remember(context) {
        runCatching { context.packageManager.getPackageInfo(context.packageName, 0).versionName }
            .getOrNull().orEmpty()
    }
    ModalBottomSheet(
        onDismissRequest = onDismiss,
        sheetState = rememberModalBottomSheetState(skipPartiallyExpanded = true),
        containerColor = DarkSurface
    ) {
        Column(
            modifier = Modifier
                .fillMaxWidth()
                .verticalScroll(rememberScrollState())
                .navigationBarsPadding()
                .padding(start = 24.dp, end = 24.dp, bottom = 24.dp),
            verticalArrangement = Arrangement.spacedBy(12.dp)
        ) {
            Title("Mesh görünümü")
            FlowRow(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                RenderMode.entries.forEach { mode ->
                    FilterChip(
                        selected = mode == renderMode,
                        onClick = { onSelectRenderMode(mode) },
                        label = { Text(mode.title, fontSize = 14.sp) }
                    )
                }
            }

            Title("Ölçümler")
            Value("Hız", "${metrics.fps.toInt()} kare/sn, kare başına ${metrics.processMs.toInt()} ms")
            Value("Model", "${"%,d".format(metrics.triangles)} üçgen, ${"%,d".format(metrics.blocks)} blok")
            Value(
                "Derinlik kaynağı",
                when (metrics.depthSource) {
                    1 -> "ARCore"
                    2 -> "Kamera (ARCore derinliği yok)"
                    else -> "Henüz yok"
                }
            )
            Row(horizontalArrangement = Arrangement.spacedBy(12.dp)) {
                metrics.depthPreview?.let { Preview(it, "Derinlik") }
                metrics.confidencePreview?.let { Preview(it, "Güven") }
            }

            Title("Motor")
            Row(verticalAlignment = Alignment.CenterVertically) {
                Column(Modifier.weight(1f)) {
                    Text("Klasik motor (Tango)", color = TextPrimary, fontSize = 15.sp)
                    Text(
                        "Karşılaştırma için. Daha yavaştır ve değiştirince tarama sıfırlanır.",
                        color = TextSecondary, fontSize = 13.sp
                    )
                }
                Switch(
                    checked = classicCore,
                    onCheckedChange = onSelectClassicCore,
                    modifier = Modifier.padding(start = 12.dp).testTag("classic_core_switch")
                )
            }

            Row(horizontalArrangement = Arrangement.spacedBy(12.dp)) {
                OutlinedButton(onClick = onOpenAnchors) { Text("İşaretler ($anchorCount)") }
                OutlinedButton(onClick = onShareLog) { Text("Günlüğü paylaş") }
            }
            Text("Sürüm $version", color = TextSecondary, fontSize = 13.sp)
        }
    }
}

@Composable
private fun Title(text: String) {
    Text(text, color = TextPrimary, fontSize = 17.sp, fontWeight = FontWeight.SemiBold)
}

@Composable
private fun Value(label: String, value: String) {
    Row(Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.SpaceBetween) {
        Text(label, color = TextSecondary, fontSize = 14.sp)
        Text(value, color = TextPrimary, fontSize = 14.sp)
    }
}

@Composable
private fun Preview(bitmap: Bitmap, label: String) {
    Column(verticalArrangement = Arrangement.spacedBy(4.dp)) {
        Image(
            bitmap = bitmap.asImageBitmap(),
            contentDescription = label,
            modifier = Modifier.size(128.dp, 96.dp).clip(RoundedCornerShape(8.dp))
        )
        Text(label, color = TextSecondary, fontSize = 13.sp)
    }
}
