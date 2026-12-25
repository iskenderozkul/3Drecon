package com.example.ui.components

import androidx.compose.foundation.background
import androidx.compose.foundation.border
import androidx.compose.foundation.clickable
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.navigationBarsPadding
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.layout.widthIn
import androidx.compose.foundation.shape.CircleShape
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.filled.AddLocationAlt
import androidx.compose.material.icons.filled.Pause
import androidx.compose.material.icons.filled.PlayArrow
import androidx.compose.material.icons.filled.RestartAlt
import androidx.compose.material.icons.filled.SaveAlt
import androidx.compose.material.icons.filled.ViewInAr
import androidx.compose.material3.Icon
import androidx.compose.material3.Surface
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.alpha
import androidx.compose.ui.draw.clip
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.vector.ImageVector
import androidx.compose.ui.platform.testTag
import androidx.compose.ui.semantics.Role
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import com.example.ui.theme.CyanAccent
import com.example.ui.theme.DarkBackground
import com.example.ui.theme.DarkSurface
import com.example.ui.theme.TextPrimary

@Composable
fun ReconControlBar(
    isScanning: Boolean,
    hasModel: Boolean,
    onToggleScan: () -> Unit,
    onReset: () -> Unit,
    onAddAnchor: () -> Unit,
    onOpenViewer: () -> Unit,
    onOpenExport: () -> Unit,
    modifier: Modifier = Modifier
) {
    Surface(
        modifier = modifier
            .fillMaxWidth()
            .navigationBarsPadding()
            .padding(horizontal = 12.dp, vertical = 12.dp),
        shape = RoundedCornerShape(32.dp),
        color = DarkSurface.copy(alpha = 0.92f)
    ) {
        Row(
            modifier = Modifier.padding(horizontal = 6.dp, vertical = 10.dp),
            horizontalArrangement = Arrangement.SpaceBetween,
            verticalAlignment = Alignment.CenterVertically
        ) {
            BarButton(Icons.Default.RestartAlt, "Sıfırla", "reset_scan_button", hasModel, onReset)
            BarButton(Icons.Default.AddLocationAlt, "İşaret", "add_anchor_button", true, onAddAnchor)
            Box(
                modifier = Modifier
                    .size(72.dp)
                    .border(3.dp, TextPrimary, CircleShape)
                    .padding(7.dp)
                    .clip(CircleShape)
                    .background(if (isScanning) TextPrimary else CyanAccent)
                    .clickable(role = Role.Button, onClick = onToggleScan)
                    .testTag("toggle_scan_button"),
                contentAlignment = Alignment.Center
            ) {
                Icon(
                    imageVector = if (isScanning) Icons.Default.Pause else Icons.Default.PlayArrow,
                    contentDescription = if (isScanning) "Taramayı duraklat" else "Taramayı sürdür",
                    tint = DarkBackground,
                    modifier = Modifier.size(32.dp)
                )
            }
            BarButton(Icons.Default.ViewInAr, "3B model", "open_viewer_button", hasModel, onOpenViewer)
            BarButton(Icons.Default.SaveAlt, "Kaydet", "export_mesh_button", hasModel, onOpenExport)
        }
    }
}

@Composable
private fun BarButton(
    icon: ImageVector,
    label: String,
    tag: String,
    enabled: Boolean,
    onClick: () -> Unit
) {
    Column(
        horizontalAlignment = Alignment.CenterHorizontally,
        verticalArrangement = Arrangement.spacedBy(4.dp),
        modifier = Modifier
            .widthIn(min = 60.dp)
            .clip(RoundedCornerShape(16.dp))
            .clickable(enabled = enabled, role = Role.Button, onClick = onClick)
            .alpha(if (enabled) 1f else 0.38f)
            .padding(vertical = 8.dp)
            .testTag(tag)
    ) {
        Icon(icon, contentDescription = null, tint = Color.White, modifier = Modifier.size(24.dp))
        Text(label, color = TextPrimary, fontSize = 12.sp, maxLines = 1)
    }
}
