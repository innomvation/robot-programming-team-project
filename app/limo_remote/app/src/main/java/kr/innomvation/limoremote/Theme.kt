package kr.innomvation.limoremote

import androidx.compose.foundation.isSystemInDarkTheme
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.Shapes
import androidx.compose.material3.darkColorScheme
import androidx.compose.material3.lightColorScheme
import androidx.compose.runtime.Composable
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.unit.dp

/** 앱 색: 남색 바탕에 따뜻한 주황 포인트 (식당 느낌). 상태 색은 뜻이 정해져 있어 다른 데 쓰지 않는다. */
object Palette {
    val Navy = Color(0xFF1F2A44)
    val NavySoft = Color(0xFF2E3B5C)
    val Accent = Color(0xFFFF8A3D)
    val Stop = Color(0xFFD32F2F)
    val StopDark = Color(0xFFB71C1C)
    val Ok = Color(0xFF2E9E6B)
    val Warn = Color(0xFFF2A93B)
    val Idle = Color(0xFF8A93A6)
    val Running = Color(0xFF3D7BF7)
}

private val Light = lightColorScheme(
    primary = Palette.Navy,
    onPrimary = Color.White,
    secondary = Palette.Accent,
    onSecondary = Color.White,
    background = Color(0xFFF3F5F9),
    surface = Color.White,
    surfaceVariant = Color(0xFFE8ECF3),
    onSurface = Color(0xFF1B2030),
    onSurfaceVariant = Color(0xFF5B6478),
    outline = Color(0xFFD3D9E4),
)

private val Dark = darkColorScheme(
    primary = Color(0xFF9DB4FF),
    onPrimary = Color(0xFF0E1630),
    secondary = Palette.Accent,
    onSecondary = Color.Black,
    background = Color(0xFF0F131C),
    surface = Color(0xFF1A2030),
    surfaceVariant = Color(0xFF252D40),
    onSurface = Color(0xFFE6E9F0),
    onSurfaceVariant = Color(0xFFA3ACC0),
    outline = Color(0xFF39425A),
)

@Composable
fun LimoTheme(content: @Composable () -> Unit) {
    MaterialTheme(
        colorScheme = if (isSystemInDarkTheme()) Dark else Light,
        shapes = Shapes(
            small = RoundedCornerShape(12.dp),
            medium = RoundedCornerShape(18.dp),
            large = RoundedCornerShape(24.dp),
        ),
        content = content,
    )
}
