package kr.innomvation.limoremote

import androidx.compose.foundation.Canvas
import androidx.compose.foundation.gestures.detectTapGestures
import androidx.compose.foundation.gestures.awaitEachGesture
import androidx.compose.foundation.gestures.detectDragGesturesAfterLongPress
import androidx.compose.material3.FilterChip
import androidx.compose.foundation.gestures.awaitFirstDown
import androidx.compose.foundation.gestures.calculateCentroid
import androidx.compose.foundation.gestures.calculatePan
import androidx.compose.foundation.gestures.calculateZoom
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.ExperimentalLayoutApi
import androidx.compose.foundation.layout.FlowRow
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.fillMaxHeight
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.material3.AlertDialog
import androidx.compose.material3.Button
import androidx.compose.material3.ButtonDefaults
import androidx.compose.material3.TextButton
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateMapOf
import androidx.compose.runtime.mutableStateOf
import androidx.compose.material3.OutlinedButton
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.runtime.setValue
import androidx.compose.ui.input.pointer.pointerInput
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
 * LIMO 가 늘 한가운데. 보이는 범위는 물체·지나온 길이 다 들어가게 저절로 맞춘다 (최소 3 m).
 */
private val GOAL = Color(0xFFB98CFF)   // 지금 가는 곳 (점선 끝). 식기함 색과 헷갈리지 않게 따로
private val PLAN = Color(0xFF3DDC97)   // 이동 경로 /plan (RViz Path 처럼 초록)
private val MYGOAL = Color(0xFFFF5FA2) // 앱이 보낸 목표 (분홍 화살표)
private val INITC = Color(0xFF4FC3F7)  // 위치 맞추기 미리보기 (하늘색)

@OptIn(ExperimentalLayoutApi::class)
@Composable
fun MapCard(pose: Pose2?, scene: Scene, live: Boolean,
            assign: String = "", canAssign: Boolean = false, onAssign: (String, Int) -> Unit = { _, _ -> },
            onAssignAll: (Map<Int, String>) -> Unit = {}, onAuto: () -> Unit = {},
            marks: List<Mark> = emptyList(), plan: List<Pose2> = emptyList(),
            goal: Pose2? = null, hasMapTf: Boolean = true,
            goalEnabled: Boolean = false,   // Nav2 를 안 쓰기로 함 (리드 11/22): 실행기 목표 입구가 정해질 때까지 숨김
            onGoal: (Pose2) -> Unit = {}, onInitialPose: (Pose2) -> Unit = {}, onCancelGoal: () -> Unit = {},
            fill: Boolean = false,     // true = 태블릿: 카드가 받은 높이를 지도로 꽉 채움
            scan: List<Pair<Float, Float>> = emptyList(),   // 라이다 점 (LIMO 기준). 지금 자세로 옮겨 옅게 그림
            furn: RemoteViewModel.FurnStatus? = null,       // 가구 다시 찾기 상태 (12/11)
            onRelearn: () -> Unit = {}, onFurnConfirm: (Boolean) -> Unit = {}) {   // 라이다 점 (LIMO 기준). 지금 자세로 옮겨 옅게 그림
    val cs = MaterialTheme.colorScheme
    val view = remember { View() }                       // 마지막으로 그린 화면 ↔ 세계 변환 (누른 곳 찾기용)
    var picking by remember { mutableStateOf<SceneObject?>(null) }
    var pickAll by remember { mutableStateOf(false) }
    val tables = scene.objects.filter { it.kind == "table" }
    val measurer = rememberTextMeasurer()
    val gridC = cs.outline.copy(alpha = 0.35f)
    // 두 손가락으로 줌·옮기기. 손대면 지도가 그 자리에 고정되고(LIMO 를 안 따라감), 두 번 탭하면 LIMO 중심 자동으로 돌아감
    // 길게 눌러 끌기: 목표 보내기 / 위치 맞추기. 누른 점 = 자리, 끈 방향 = LIMO 가 볼 방향
    var initMode by remember { mutableStateOf(false) }
    var drag by remember { mutableStateOf<Pair<Pair<Double, Double>, Pair<Double, Double>?>?>(null) }   // (누른 점, 지금 손가락) 세계 좌표
    var pending by remember { mutableStateOf<Pose2?>(null) }   // 확인 창에 띄울 자세
    fun dragPose(): Pose2? {
        val d = drag ?: return null
        val (a, b) = d
        val yaw = if (b != null && Math.hypot(b.first - a.first, b.second - a.second) > 0.08) Math.atan2(b.second - a.second, b.first - a.first)
            else pose?.let { Math.atan2(a.second - it.y, a.first - it.x) } ?: 0.0     // 안 끌었으면 LIMO 에서 그 점을 보는 방향
        return Pose2(a.first, a.second, yaw)
    }
    var manual by remember { mutableStateOf<Triple<Double, Double, Float>?>(null) }   // (가운데 x, y, 축척 px/m)
    SectionCardPublic("실시간 위치", modifier = if (fill) Modifier.fillMaxHeight() else Modifier, trailing = {
        Row(verticalAlignment = Alignment.CenterVertically) {
            Box(Modifier.size(8.dp).clip(CircleShape).background(if (live) Palette.Ok else Palette.Idle))
            Spacer(Modifier.width(6.dp))
            Text(if (live) "실시간" else "자세 안 옴", fontSize = 12.sp, color = cs.onSurfaceVariant)
        }
    }) {
        // 식탁 번호 안내 (실행기 status 의 table_assign)
        val unnumbered = tables.any { it.number == null }
        // 번호 지정은 예비 기능: 기본(고정 지도)에서는 숨기고, 실행기가 지정이 필요하다고 하거나 번호 없는 식탁이 있을 때만 보인다
        val showAssign = tables.isNotEmpty() && (assign == "needed" || assign == "default" || unnumbered)
        if (showAssign) {
            val need = assign == "needed" || unnumbered
            Text(
                if (need) "식탁 번호를 정해 주세요 — 지도에서 식탁을 눌러 1번·2번을 고르세요"
                else "기본 규칙으로 식탁 번호를 붙였어요. 다르면 식탁을 눌러 바꾸세요",
                Modifier.fillMaxWidth().clip(RoundedCornerShape(10.dp))
                    .background((if (need) Palette.Warn else Palette.Running).copy(alpha = 0.16f)).padding(horizontal = 12.dp, vertical = 8.dp),
                color = if (need) Palette.Warn else cs.onSurface, fontSize = 13.sp, fontWeight = FontWeight.SemiBold,
            )
        }
        if (showAssign) Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
            OutlinedButton(onClick = onAuto, enabled = canAssign, modifier = Modifier.weight(1f)) { Text("자동 번호", fontSize = 14.sp) }
            OutlinedButton(onClick = { pickAll = true }, enabled = canAssign, modifier = Modifier.weight(1f)) { Text("한꺼번에 지정", fontSize = 14.sp) }
        }
        if (goalEnabled) Row(verticalAlignment = Alignment.CenterVertically, horizontalArrangement = Arrangement.spacedBy(8.dp)) {
            FilterChip(selected = !initMode, onClick = { initMode = false }, label = { Text("목표 보내기") })
            FilterChip(selected = initMode, onClick = { initMode = true }, label = { Text("위치 맞추기") })
            Spacer(Modifier.weight(1f))
            // 12/11 리드: 지금 자리에서 보이는 가구로 저장 자리를 다시 잡음 (돌지 않음). 하늘색 '(보임)' 이 지금 보이는 가구
            OutlinedButton(onClick = onRelearn, enabled = furn?.state != "relearning") {
                Text(if (furn?.state == "relearning") "가구 찾는 중…" else "가구 다시 찾기", fontSize = 14.sp)
            }
            if (goal != null) OutlinedButton(onClick = onCancelGoal, colors = ButtonDefaults.outlinedButtonColors(contentColor = Palette.Stop)) {
                Text("목표 취소", fontSize = 14.sp)
            }
        }
        if (furn != null && furn.state in setOf("proposal", "error", "rejected", "saved", "cancelled")) {
            val prop = furn.state == "proposal"
            val bad = furn.state == "error" || furn.state == "rejected"
            Column(Modifier.fillMaxWidth().clip(RoundedCornerShape(10.dp))
                .background((if (bad) Palette.Warn else Palette.Running).copy(alpha = 0.16f)).padding(horizontal = 12.dp, vertical = 8.dp),
                verticalArrangement = Arrangement.spacedBy(6.dp)) {
                Text(furn.message, fontSize = 13.sp, fontWeight = FontWeight.SemiBold, color = if (bad) Palette.Warn else cs.onSurface)
                if (prop) Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                    Button(onClick = { onFurnConfirm(true) }, modifier = Modifier.weight(1f)) { Text("이 자리로 저장", fontSize = 14.sp) }
                    OutlinedButton(onClick = { onFurnConfirm(false) }, modifier = Modifier.weight(1f)) { Text("취소", fontSize = 14.sp) }
                }
            }
        }
        if (goalEnabled) Text(if (initMode) "지도를 길게 눌러 LIMO 가 있는 자리를 고르고, 끌어서 LIMO 가 보는 방향을 정하세요"
            else "지도를 길게 눌러 갈 자리를 고르고, 끌어서 도착 방향을 정하세요", fontSize = 12.sp, color = cs.onSurfaceVariant)
        val mapSize = if (fill) Modifier.fillMaxWidth().weight(1f) else Modifier.fillMaxWidth().aspectRatio(1.1f)
        Box(mapSize.clip(MaterialTheme.shapes.medium).background(cs.surfaceVariant.copy(alpha = 0.5f))) {
            Canvas(Modifier.fillMaxSize().pointerInput(tables) {
                detectTapGestures(onDoubleTap = { manual = null }, onLongPress = { }) { off ->
                    val (wx, wy) = view.toWorld(off)
                    tables.firstOrNull { it.contains(wx, wy) }?.let { picking = it }
                }
            }.pointerInput(goalEnabled) {
                if (goalEnabled) detectDragGesturesAfterLongPress(
                    onDragStart = { off -> drag = view.toWorld(off) to null },
                    onDrag = { ch, _ -> ch.consume(); drag = drag?.let { it.first to view.toWorld(ch.position) } },
                    onDragEnd = { pending = dragPose(); drag = null },
                    onDragCancel = { drag = null },
                )
            }.pointerInput(Unit) {
                // 두 손가락일 때만 (한 손가락 끌기는 화면 스크롤로 남겨 둠)
                awaitEachGesture {
                    awaitFirstDown(requireUnconsumed = false)
                    do {
                        val ev = awaitPointerEvent()
                        val down = ev.changes.filter { it.pressed }
                        if (down.size < 2) continue
                        val zoom = ev.calculateZoom(); val pan = ev.calculatePan(); val centroid = ev.calculateCentroid()
                        ev.changes.forEach { it.consume() }
                        val m = manual ?: Triple(view.cx, view.cy, view.scale)
                        val sc = (m.third * zoom).coerceIn(15f, 2000f)
                        // 손가락 사이 점이 제자리에 있게 줌 + 끈 만큼 옮김 (화면 세로 = 세계 x, 가로 = 세계 y)
                        val (wx, wy) = view.toWorld(centroid)
                        var cx = wx - (wx - m.first) * m.third / sc
                        var cy = wy - (wy - m.second) * m.third / sc
                        cx += pan.y / sc; cy += pan.x / sc
                        manual = Triple(cx, cy, sc)
                    } while (ev.changes.any { it.pressed })
                }
            }) {
                // 1) 보이는 범위 (세계 x = 화면 위, 세계 y = 화면 왼쪽)
                val xs = ArrayList<Double>(); val ys = ArrayList<Double>()
                fun add(x: Double, y: Double) { xs += x; ys += y }
                add(0.0, 0.0)
                pose?.let { add(it.x, it.y) }
                scene.objects.forEach { o -> val r = max(o.w, o.h) / 2; add(o.x - r, o.y - r); add(o.x + r, o.y + r) }
                scene.goal?.let { add(it.x, it.y) }
                marks.forEach { add(it.x, it.y) }
                plan.forEach { add(it.x, it.y) }
                goal?.let { add(it.x, it.y) }
                val pad = 0.5
                var minX = xs.min() - pad; var maxX = xs.max() + pad; var minY = ys.min() - pad; var maxY = ys.max() + pad
                // LIMO 가 있으면 LIMO 를 한가운데에 두고, 물체·경로가 다 들어가게 양쪽을 같은 폭으로 넓힘 (리드 11/19)
                val m = manual
                val cx = m?.first ?: pose?.x ?: ((minX + maxX) / 2); val cy = m?.second ?: pose?.y ?: ((minY + maxY) / 2)
                val spanX = max(2 * max(maxX - cx, cx - minX), 3.0); val spanY = max(2 * max(maxY - cy, cy - minY), 3.0)
                // 화면 세로 = 세계 x, 가로 = 세계 y
                val scale = m?.third ?: min(size.height / spanX, size.width / spanY).toFloat()
                view.set(cx, cy, scale, size.width, size.height)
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

                // 3-1) RViz 표시용 도형 (/ts/demo/markers): 가구 상판·다리·후보·주차 자리·놓을 자리. 실행기 색 그대로
                marks.forEach { mk ->
                    val col = Color(mk.r, mk.g, mk.b, mk.a.coerceIn(0.15f, 1f))
                    when (mk.type) {
                        "cube" -> {
                            val c = cos(mk.yaw); val s = sin(mk.yaw)
                            val pts = listOf(-1 to -1, 1 to -1, 1 to 1, -1 to 1).map { (a, b) ->
                                val dx = a * mk.sx / 2; val dy = b * mk.sy / 2
                                P(mk.x + c * dx - s * dy, mk.y + s * dx + c * dy)
                            }
                            val path = Path().apply { moveTo(pts[0].x, pts[0].y); pts.drop(1).forEach { lineTo(it.x, it.y) }; close() }
                            drawPath(path, col.copy(alpha = col.alpha * 0.45f))
                            drawPath(path, col, style = Stroke(1.5.dp.toPx()))
                        }
                        "cylinder", "sphere" -> drawCircle(col, max((mk.sx / 2 * scale).toFloat(), 2.5.dp.toPx()), P(mk.x, mk.y))
                        "arrow" -> {
                            val a = P(mk.x, mk.y)
                            val b = P(mk.x + cos(mk.yaw) * mk.sx, mk.y + sin(mk.yaw) * mk.sx)
                            drawLine(col, a, b, 2.5.dp.toPx(), cap = StrokeCap.Round)
                            drawCircle(col, 3.dp.toPx(), b)
                        }
                        "text" -> if (scene.objects.isEmpty() || mk.ns != "labels") {   // 식탁 이름은 아래 번호 원과 겹치므로 scene 이 있으면 뺌
                            val white = mk.r > 0.9f && mk.g > 0.9f && mk.b > 0.9f
                            label(measurer, mk.text, P(mk.x, mk.y) + Offset(4.dp.toPx(), 2.dp.toPx()), if (white) cs.onSurface else col)
                        }
                    }
                }

                // 3-2) 이동 경로 (/plan)
                if (plan.size >= 2) {
                    val path = Path().apply {
                        val f = P(plan[0].x, plan[0].y); moveTo(f.x, f.y)
                        plan.drop(1).forEach { val q = P(it.x, it.y); lineTo(q.x, q.y) }
                    }
                    drawPath(path, PLAN, style = Stroke(2.5.dp.toPx(), cap = StrokeCap.Round))
                }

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
                    if (o.kind == "table") {
                        // 식탁 번호를 크게 (번호 없으면 "?")
                        val ctr = P(o.x, o.y)
                        val r = 15.dp.toPx()
                        drawCircle(if (o.number != null) col else Palette.Warn, r, ctr)
                        val t = measurer.measure(o.number?.toString() ?: "?", TextStyle(color = Color.White, fontSize = 18.sp, fontWeight = FontWeight.Black))
                        drawText(t, topLeft = ctr - Offset(t.size.width / 2f, t.size.height / 2f))
                        if (o.merged) {    // 붙인 식탁: 번호 원 왼쪽 위에 "합쳐짐"
                            val m = measurer.measure("합쳐짐", TextStyle(color = Color.White, fontSize = 10.sp, fontWeight = FontWeight.Bold))
                            val tl = ctr + Offset(-r * 0.55f - m.size.width - 8.dp.toPx(), -r * 0.9f)
                            drawRoundRect(Palette.Ok, tl - Offset(4.dp.toPx(), 1.dp.toPx()),
                                androidx.compose.ui.geometry.Size(m.size.width + 8.dp.toPx(), m.size.height + 2.dp.toPx()),
                                androidx.compose.ui.geometry.CornerRadius(6.dp.toPx()))
                            drawText(m, topLeft = tl)
                        }
                        if (o.number != null && o.numberByKo.isNotEmpty()) {     // 누가 붙였나 (앱/자동/기본) 작게
                            // 번호 원 오른쪽 아래에 작은 알약 (라이다 점·테두리와 안 겹치게 바탕을 깔아 둠)
                            val b = measurer.measure(o.numberByKo, TextStyle(color = Color.White, fontSize = 10.sp, fontWeight = FontWeight.Bold))
                            val tl = ctr + Offset(r * 0.55f, r * 0.35f)
                            drawRoundRect(Palette.Navy, tl - Offset(4.dp.toPx(), 1.dp.toPx()),
                                androidx.compose.ui.geometry.Size(b.size.width + 8.dp.toPx(), b.size.height + 2.dp.toPx()),
                                androidx.compose.ui.geometry.CornerRadius(6.dp.toPx()))
                            drawText(b, topLeft = tl)
                        }
                    } else {
                        label(measurer, o.label, P(o.x, o.y) - Offset(14.dp.toPx(), 7.dp.toPx()), col, bold = true)
                    }
                }

                // 4.5) 라이다 점 (옅은 회색, 범위 계산에는 안 넣음: 먼 벽 때문에 지도가 작아지지 않게)
                if (pose != null && scan.isNotEmpty()) {
                    val c = cos(pose.yaw); val s = sin(pose.yaw)
                    val r = 1.6.dp.toPx(); val col = cs.onSurface.copy(alpha = 0.35f)
                    scan.forEach { (lx, ly) -> drawCircle(col, r, P(pose.x + c * lx - s * ly, pose.y + s * lx + c * ly)) }
                }

                // 5) 지나온 길은 그리지 않는다 (11/25 리드: 선이 지도를 지저분하게 함)

                // 6) 갈 곳 (점선)
                if (pose != null && scene.goal != null) {
                    val gp = P(scene.goal.x, scene.goal.y)
                    drawLine(GOAL, P(pose.x, pose.y), gp, 2.dp.toPx(),
                        pathEffect = PathEffect.dashPathEffect(floatArrayOf(10f, 10f)))
                    drawCircle(GOAL, 6.dp.toPx(), gp)
                    drawCircle(Color.White, 2.5.dp.toPx(), gp)
                }

                // 7) 앱이 보낸 목표 (분홍 화살표) + 길게 눌러 끄는 중인 미리보기
                fun poseArrow(p: Pose2, col: Color, dashed: Boolean) {
                    val a = P(p.x, p.y)
                    val b = P(p.x + cos(p.yaw) * 0.35, p.y + sin(p.yaw) * 0.35)
                    drawCircle(col, 9.dp.toPx(), a, style = Stroke(2.5.dp.toPx(), pathEffect = if (dashed) PathEffect.dashPathEffect(floatArrayOf(8f, 6f)) else null))
                    drawCircle(col, 3.dp.toPx(), a)
                    drawLine(col, a, b, 3.dp.toPx(), cap = StrokeCap.Round)
                    val ang = Math.atan2((b.y - a.y).toDouble(), (b.x - a.x).toDouble())
                    val h = 9.dp.toPx()
                    val head = Path().apply {
                        moveTo(b.x, b.y)
                        lineTo((b.x - h * cos(ang - 0.5)).toFloat(), (b.y - h * sin(ang - 0.5)).toFloat())
                        lineTo((b.x - h * cos(ang + 0.5)).toFloat(), (b.y - h * sin(ang + 0.5)).toFloat()); close()
                    }
                    drawPath(head, col)
                }
                goal?.let { poseArrow(it, MYGOAL, false); label(measurer, "목표", P(it.x, it.y) + Offset(10.dp.toPx(), 6.dp.toPx()), MYGOAL, bold = true) }
                dragPose()?.let { poseArrow(it, if (initMode) INITC else MYGOAL, true) }
                pending?.let { poseArrow(it, if (initMode) INITC else MYGOAL, true) }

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
            if (manual != null)
                Text("고정됨 · 두 번 탭하면 LIMO 따라가기", Modifier.align(Alignment.TopEnd).padding(6.dp).clip(RoundedCornerShape(8.dp))
                    .background(cs.surface.copy(alpha = 0.8f)).padding(horizontal = 8.dp, vertical = 3.dp), fontSize = 11.sp, color = cs.onSurfaceVariant)
            if (showAssign)
                Text("식탁을 누르면 번호를 바꿀 수 있어요", Modifier.align(Alignment.BottomCenter).padding(6.dp),
                    fontSize = 11.sp, color = cs.onSurfaceVariant)
            if (pose == null)
                Text("LIMO 자세(/odometry/filtered)가 아직 안 옵니다", Modifier.align(Alignment.Center).padding(16.dp),
                    color = cs.onSurfaceVariant, fontSize = 13.sp)
        }
        // 항목이 많아 좁은 폰에서 넘치면 다음 줄로 (글자가 세로로 깨지지 않게)
        FlowRow(horizontalArrangement = Arrangement.spacedBy(10.dp), verticalArrangement = Arrangement.spacedBy(4.dp)) {
            Legend(Palette.Running, "LIMO"); Legend(Palette.Accent, "식기함"); Legend(Palette.Ok, "식탁")
            Legend(GOAL, "목적지"); Legend(PLAN, "경로"); if (goalEnabled) Legend(MYGOAL, "목표")
        }
    }

    pending?.let { p ->
        AlertDialog(
            onDismissRequest = { pending = null },
            title = { Text(if (initMode) "LIMO 가 여기 있다고 알릴까요?" else "이 자리로 보낼까요?", fontWeight = FontWeight.Bold) },
            text = {
                Column(verticalArrangement = Arrangement.spacedBy(6.dp)) {
                    Text("화살표 = " + (if (initMode) "LIMO 가 보는 방향" else "도착했을 때 LIMO 가 볼 방향"), fontSize = 14.sp)
                    if (!hasMapTf && initMode) Text("위치 추정 값(map→odom)이 아직 안 와서 map = odom 으로 계산합니다", fontSize = 12.sp, color = Palette.Warn)
                    if (!initMode) Text("멈추려면 '목표 취소' 또는 비상 정지", fontSize = 12.sp, color = cs.onSurfaceVariant)
                }
            },
            confirmButton = {
                Button(onClick = { if (initMode) onInitialPose(p) else onGoal(p); pending = null }, enabled = canAssign,
                    colors = ButtonDefaults.buttonColors(containerColor = if (initMode) INITC else MYGOAL)) {
                    Text(if (initMode) "위치 맞추기" else "보내기", fontWeight = FontWeight.Bold)
                }
            },
            dismissButton = { TextButton(onClick = { pending = null }) { Text("취소") } },
        )
    }

    if (pickAll) {
        // 한꺼번에: 식탁마다 번호 하나씩, 겹치면 보내기 막음
        val choice = remember(tables) { mutableStateMapOf<String, Int>().apply { tables.forEach { t -> t.number?.let { put(t.id, it) } } } }
        val nums = (1..Topics.MAX_TABLE)
        val valid = choice.size == minOf(tables.size, Topics.MAX_TABLE) && choice.values.toSet().size == choice.size
        AlertDialog(
            onDismissRequest = { pickAll = false },
            title = { Text("식탁 번호 한꺼번에", fontWeight = FontWeight.Bold) },
            text = {
                Column(verticalArrangement = Arrangement.spacedBy(10.dp)) {
                    tables.forEach { t ->
                        Row(verticalAlignment = Alignment.CenterVertically) {
                            Text("${t.id}  (${"%.1f".format(t.x)}, ${"%.1f".format(t.y)} m)", fontSize = 14.sp, modifier = Modifier.weight(1f))
                            nums.forEach { n ->
                                val sel = choice[t.id] == n
                                if (sel) Button(onClick = { choice.remove(t.id) }, modifier = Modifier.padding(start = 6.dp),
                                    colors = ButtonDefaults.buttonColors(containerColor = Palette.Ok)) { Text("${n}번") }
                                else OutlinedButton(onClick = { choice[t.id] = n }, modifier = Modifier.padding(start = 6.dp)) { Text("${n}번") }
                            }
                        }
                    }
                    Text(if (valid) "이대로 보냅니다" else "식탁마다 다른 번호를 하나씩 골라 주세요", fontSize = 12.sp,
                        color = if (valid) cs.onSurfaceVariant else Palette.Warn)
                }
            },
            confirmButton = {
                Button(onClick = { onAssignAll(choice.entries.associate { it.value to it.key }); pickAll = false },
                    enabled = valid && canAssign) { Text("보내기") }
            },
            dismissButton = { TextButton(onClick = { pickAll = false }) { Text("취소") } },
        )
    }
    picking?.let { t ->
        AlertDialog(
            onDismissRequest = { picking = null },
            title = { Text("이 식탁은 몇 번인가요?", fontWeight = FontWeight.Bold) },
            text = {
                Column(verticalArrangement = Arrangement.spacedBy(10.dp)) {
                    Text("지금: ${t.label} (id ${t.id})", fontSize = 14.sp, color = cs.onSurfaceVariant)
                    Row(horizontalArrangement = Arrangement.spacedBy(10.dp)) {
                        (1..Topics.MAX_TABLE).forEach { n ->
                            Button(onClick = { onAssign(t.id, n); picking = null }, enabled = canAssign,
                                modifier = Modifier.weight(1f).height(56.dp),
                                colors = ButtonDefaults.buttonColors(containerColor = Palette.Ok)) {
                                Text("${n}번", fontSize = 20.sp, fontWeight = FontWeight.Bold)
                            }
                        }
                    }
                    if (!canAssign) Text("LIMO 와 연결돼야 보낼 수 있어요", fontSize = 12.sp, color = Palette.Stop)
                    else Text("이 식탁 하나만 보냅니다. 다른 식탁 번호는 LIMO 가 정리해 지도로 알려 줍니다.", fontSize = 12.sp, color = cs.onSurfaceVariant)
                }
            },
            confirmButton = {},
            dismissButton = { TextButton(onClick = { picking = null }) { Text("취소") } },
        )
    }
}

/** 마지막으로 그린 지도의 화면 ↔ 세계 변환 (화면 세로 = 세계 x, 가로 = 세계 y) */
private class View {
    var cx = 0.0; var cy = 0.0; var scale = 1f; var w = 1f; var h = 1f
    fun set(cx: Double, cy: Double, scale: Float, w: Float, h: Float) { this.cx = cx; this.cy = cy; this.scale = scale; this.w = w; this.h = h }
    fun toWorld(o: Offset): Pair<Double, Double> = (cx + (h / 2 - o.y) / scale) to (cy + (w / 2 - o.x) / scale)
}

private fun DrawScope.label(m: androidx.compose.ui.text.TextMeasurer, t: String, at: Offset, c: Color, bold: Boolean = false) {
    // 줌·옮기기로 글자가 지도 칸 밖으로 나가면 그리지 않음. drawText(measurer, 글, 위치)는 위치가 칸 밖이면
    // 남은 높이가 음수가 되어 앱이 죽었다 (11/23 탭 두 손가락 줌). 먼저 재고(크기 제한 없음) 결과를 그린다
    if (t.isEmpty() || at.x > size.width || at.y > size.height || at.x < -400f || at.y < -100f) return
    val r = m.measure(t, TextStyle(color = c, fontSize = 11.sp, fontWeight = if (bold) FontWeight.Bold else FontWeight.Medium))
    drawText(r, topLeft = at)
}

@Composable
private fun Legend(c: Color, t: String) {
    Row(verticalAlignment = Alignment.CenterVertically) {
        Box(Modifier.size(9.dp).clip(CircleShape).background(c))
        Spacer(Modifier.width(5.dp))
        Text(t, fontSize = 12.sp, color = MaterialTheme.colorScheme.onSurfaceVariant)
    }
}
