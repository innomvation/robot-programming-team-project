package kr.innomvation.limoremote

import androidx.compose.foundation.Canvas
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.aspectRatio
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.shape.CircleShape
import androidx.compose.foundation.background
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.remember
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.Path
import androidx.compose.ui.graphics.PathEffect
import androidx.compose.ui.graphics.StrokeCap
import androidx.compose.ui.graphics.drawscope.DrawScope
import androidx.compose.ui.graphics.drawscope.Stroke
import androidx.compose.ui.graphics.drawscope.rotate
import androidx.compose.ui.text.TextStyle
import androidx.compose.ui.text.drawText
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.text.rememberTextMeasurer
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import kotlin.math.cos
import kotlin.math.floor
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sin

/**
 * 위에서 본 지도 (출발 자리 home 기준 odom 좌표, 위쪽 = +x 앞, 왼쪽 = +y). LIMO·지나온 길·라이다 점·식기함/식탁·갈 곳을 그린다.
 * 보이는 범위는 LIMO·물체·지나온 길이 다 들어가게 저절로 맞춘다 (최소 3 m).
 */
private val GOAL = Color(0xFFB98CFF)   // 지금 가는 곳 (점선 끝). 식기함 색과 헷갈리지 않게 따로

@Composable
fun MapCard(pose: Pose2?, trail: List<Pose2>, scan: List<Pair<Float, Float>>, scene: Scene, live: Boolean) {
    val cs = MaterialTheme.colorScheme
    val measurer = rememberTextMeasurer()
    val gridC = cs.outline.copy(alpha = 0.35f)
    val scanC = cs.onSurfaceVariant.copy(alpha = 0.75f)
    SectionCardPublic("실시간 위치", trailing = {
        Row(verticalAlignment = Alignment.CenterVertically) {
            Box(Modifier.size(8.dp).clip(CircleShape).background(if (live) Palette.Ok else Palette.Idle))
            Spacer(Modifier.width(6.dp))
            Text(if (live) "실시간" else "자세 안 옴", fontSize = 12.sp, color = cs.onSurfaceVariant)
        }
    }) {
        Box(Modifier.fillMaxWidth().aspectRatio(1.1f).clip(MaterialTheme.shapes.medium).background(cs.surfaceVariant.copy(alpha = 0.5f))) {
            Canvas(Modifier.fillMaxWidth().aspectRatio(1.1f)) {
                // 1) 보이는 범위 (세계 x = 화면 위, 세계 y = 화면 왼쪽)
                val xs = ArrayList<Double>(); val ys = ArrayList<Double>()
                fun add(x: Double, y: Double) { xs += x; ys += y }
                add(0.0, 0.0)
                pose?.let { add(it.x, it.y) }
                trail.forEach { add(it.x, it.y) }
                scene.objects.forEach { o -> val r = max(o.w, o.h) / 2; add(o.x - r, o.y - r); add(o.x + r, o.y + r) }
                scene.goal?.let { add(it.x, it.y) }
                val pad = 0.5
                var minX = xs.min() - pad; var maxX = xs.max() + pad; var minY = ys.min() - pad; var maxY = ys.max() + pad
                val spanX = max(maxX - minX, 3.0); val spanY = max(maxY - minY, 3.0)
                val cx = (minX + maxX) / 2; val cy = (minY + maxY) / 2
                // 화면 세로 = 세계 x, 가로 = 세계 y
                val scale = min(size.height / spanX, size.width / spanY).toFloat()
                fun P(x: Double, y: Double) = Offset(
                    (size.width / 2 - (y - cy) * scale).toFloat(),
                    (size.height / 2 - (x - cx) * scale).toFloat(),
                )

                // 2) 0.5 m 격자
                minX = cx - size.height / 2 / scale; maxX = cx + size.height / 2 / scale
                minY = cy - size.width / 2 / scale; maxY = cy + size.width / 2 / scale
                var g = floor(minX / 0.5) * 0.5
                while (g <= maxX) { drawLine(gridC, P(g, minY), P(g, maxY), 1f); g += 0.5 }
                g = floor(minY / 0.5) * 0.5
                while (g <= maxY) { drawLine(gridC, P(minX, g), P(maxX, g), 1f); g += 0.5 }

                // 3) 출발 자리
                drawCircle(Palette.Idle, 5.dp.toPx(), P(0.0, 0.0), style = Stroke(2.dp.toPx()))
                label(measurer, "출발", P(0.0, 0.0) + Offset(8.dp.toPx(), 2.dp.toPx()), Palette.Idle)

                // 4) 식기함·식탁
                scene.objects.forEach { o ->
                    val col = when (o.kind) { "holder" -> Palette.Accent; "table" -> Palette.Ok; else -> Palette.Idle }
                    val c = cos(o.yaw); val s = sin(o.yaw)
                    val pts = listOf(-1 to -1, 1 to -1, 1 to 1, -1 to 1).map { (a, b) ->
                        val dx = a * o.w / 2; val dy = b * o.h / 2
                        P(o.x + c * dx - s * dy, o.y + s * dx + c * dy)
                    }
                    val path = Path().apply { moveTo(pts[0].x, pts[0].y); pts.drop(1).forEach { lineTo(it.x, it.y) }; close() }
                    drawPath(path, col.copy(alpha = if (o.confirmed) 0.22f else 0.08f))
                    // 아직 가까이서 모서리까지 안 맞춘 가구는 점선
                    drawPath(path, col, style = Stroke(2.dp.toPx(),
                        pathEffect = if (o.confirmed) null else PathEffect.dashPathEffect(floatArrayOf(8f, 8f))))
                    label(measurer, o.name.ifEmpty { o.kind }, P(o.x, o.y) - Offset(14.dp.toPx(), 7.dp.toPx()), col, bold = true)
                }

                // 5) 지나온 길
                if (trail.size >= 2) {
                    val path = Path().apply {
                        val f = P(trail[0].x, trail[0].y); moveTo(f.x, f.y)
                        trail.drop(1).forEach { val q = P(it.x, it.y); lineTo(q.x, q.y) }
                    }
                    drawPath(path, Palette.Running.copy(alpha = 0.55f), style = Stroke(3.dp.toPx(), cap = StrokeCap.Round))
                }

                // 6) 갈 곳 (점선)
                if (pose != null && scene.goal != null) {
                    val gp = P(scene.goal.x, scene.goal.y)
                    drawLine(GOAL, P(pose.x, pose.y), gp, 2.dp.toPx(),
                        pathEffect = PathEffect.dashPathEffect(floatArrayOf(10f, 10f)))
                    drawCircle(GOAL, 6.dp.toPx(), gp)
                    drawCircle(Color.White, 2.5.dp.toPx(), gp)
                }

                // 7) 라이다 점 (LIMO 기준 → 세계)
                if (pose != null) {
                    val c = cos(pose.yaw); val s = sin(pose.yaw)
                    scan.forEach { (lx, ly) ->
                        drawCircle(scanC, 1.6.dp.toPx(), P(pose.x + c * lx - s * ly, pose.y + s * lx + c * ly))
                    }
                }

                // 8) LIMO (몸 0.32 x 0.22 m + 앞 방향 화살표)
                if (pose != null) {
                    val ctr = P(pose.x, pose.y)
                    val L = 0.32f * scale; val W = 0.22f * scale
                    // 화면에서 세계 yaw=0(위쪽)일 때 회전 0. 세계 yaw 가 +면 왼쪽으로 돈다 → 화면 회전은 -yaw
                    rotate(-Math.toDegrees(pose.yaw).toFloat(), ctr) {
                        drawRoundRect(Palette.Running, Offset(ctr.x - W / 2, ctr.y - L / 2),
                            androidx.compose.ui.geometry.Size(W, L), androidx.compose.ui.geometry.CornerRadius(W * 0.25f))
                        val tip = Offset(ctr.x, ctr.y - L / 2 - 6.dp.toPx())
                        val arrow = Path().apply {
                            moveTo(tip.x, tip.y); lineTo(ctr.x - W * 0.32f, ctr.y - L * 0.12f); lineTo(ctr.x + W * 0.32f, ctr.y - L * 0.12f); close()
                        }
                        drawPath(arrow, Color.White)
                    }
                }
            }
            if (pose == null)
                Text("LIMO 자세(/odometry/filtered)가 아직 안 옵니다", Modifier.align(Alignment.Center).padding(16.dp),
                    color = cs.onSurfaceVariant, fontSize = 13.sp)
        }
        Row(horizontalArrangement = Arrangement.spacedBy(10.dp)) {
            Legend(Palette.Running, "LIMO"); Legend(Palette.Accent, "식기함"); Legend(Palette.Ok, "식탁")
            Legend(GOAL, "목적지"); Legend(scanC, "라이다")
        }
    }
}

private fun DrawScope.label(m: androidx.compose.ui.text.TextMeasurer, t: String, at: Offset, c: Color, bold: Boolean = false) {
    drawText(m, t, at, TextStyle(color = c, fontSize = 11.sp, fontWeight = if (bold) FontWeight.Bold else FontWeight.Medium))
}

@Composable
private fun Legend(c: Color, t: String) {
    Row(verticalAlignment = Alignment.CenterVertically) {
        Box(Modifier.size(9.dp).clip(CircleShape).background(c))
        Spacer(Modifier.width(5.dp))
        Text(t, fontSize = 12.sp, color = MaterialTheme.colorScheme.onSurfaceVariant)
    }
}
