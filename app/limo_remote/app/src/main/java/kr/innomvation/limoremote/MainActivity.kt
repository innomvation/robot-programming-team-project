package kr.innomvation.limoremote

import android.os.Bundle
import android.view.WindowManager
import androidx.activity.ComponentActivity
import androidx.activity.compose.setContent
import androidx.activity.enableEdgeToEdge
import androidx.activity.viewModels
import androidx.compose.animation.AnimatedVisibility
import androidx.compose.animation.animateColorAsState
import androidx.compose.animation.core.animateFloatAsState
import androidx.compose.animation.fadeIn
import androidx.compose.animation.fadeOut
import androidx.compose.foundation.BorderStroke
import androidx.compose.foundation.background
import androidx.compose.foundation.border
import androidx.compose.foundation.clickable
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.BoxWithConstraints
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.ColumnScope
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxHeight
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.safeDrawingPadding
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.shape.CircleShape
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.foundation.text.KeyboardOptions
import androidx.compose.foundation.verticalScroll
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.filled.Check
import androidx.compose.material.icons.filled.Home
import androidx.compose.material.icons.filled.Person
import androidx.compose.material.icons.filled.Send
import androidx.compose.material.icons.filled.Settings
import androidx.compose.material.icons.filled.Warning
import androidx.compose.material3.AlertDialog
import androidx.compose.material3.Button
import androidx.compose.material3.ButtonDefaults
import androidx.compose.material3.Icon
import androidx.compose.material3.IconButton
import androidx.compose.material3.LinearProgressIndicator
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.OutlinedTextField
import androidx.compose.material3.Surface
import androidx.compose.material3.Text
import androidx.compose.material3.TextButton
import androidx.compose.runtime.Composable
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.collectAsState
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableIntStateOf
import androidx.compose.runtime.mutableLongStateOf
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.platform.LocalConfiguration
import androidx.compose.ui.draw.alpha
import androidx.compose.ui.draw.clip
import androidx.compose.ui.draw.shadow
import androidx.compose.ui.graphics.Brush
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.text.input.KeyboardType
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import kotlinx.coroutines.delay
import kotlinx.coroutines.launch
import androidx.compose.animation.core.Animatable
import androidx.compose.foundation.gestures.detectHorizontalDragGestures
import androidx.compose.foundation.layout.offset
import androidx.compose.ui.input.pointer.pointerInput
import androidx.compose.ui.layout.onSizeChanged
import androidx.compose.ui.unit.IntOffset
import androidx.compose.runtime.rememberCoroutineScope
import kotlin.math.roundToInt

class MainActivity : ComponentActivity() {
    private val vm: RemoteViewModel by viewModels()

    override fun onCreate(savedInstanceState: Bundle?) {
        enableEdgeToEdge()
        super.onCreate(savedInstanceState)
        window.addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON)   // 시연 중 화면이 꺼져 정지 버튼이 사라지지 않게
        setContent {
            LimoTheme {
                Surface(Modifier.fillMaxSize(), color = MaterialTheme.colorScheme.background) { RemoteScreen(vm) }
            }
        }
    }
}

// 시연 순서 (실행기 objects 기본 순서). 상태의 item 이 이 중 몇 번째인지로 진행 막대를 그린다.
private val ITEMS = listOf("plate" to "접시", "cup" to "컵", "spoon" to "숟가락", "chopsticks" to "젓가락")
private val STEPS = listOf("holder" to "이동", "pick" to "집기", "table" to "식탁", "place" to "놓기")

@Composable
fun RemoteScreen(vm: RemoteViewModel) {
    val conn by vm.bridge.conn.collectAsState()
    val err by vm.bridge.error.collectAsState()
    val status by vm.status.collectAsState()
    val statusAt by vm.statusAt.collectAsState()
    val say by vm.say.collectAsState()
    val notice by vm.notice.collectAsState()
    val pose by vm.pose.collectAsState()
    val poseAt by vm.poseAt.collectAsState()
    val scan by vm.scan.collectAsState()
    val scene by vm.scene.collectAsState()
    val arm by vm.arm.collectAsState()
    val armAt by vm.armAt.collectAsState()
    val loc by vm.loc.collectAsState()
    val locAt by vm.locChangedAt.collectAsState()
    var showSettings by remember { mutableStateOf(vm.host.isBlank()) }
    var nowMs by remember { mutableLongStateOf(System.currentTimeMillis()) }
    LaunchedEffect(Unit) { while (true) { delay(1000); nowMs = System.currentTimeMillis() } }
    val connected = conn == RosBridge.Conn.CONNECTED
    val frame by vm.frame.collectAsState()
    val marks by vm.marks.collectAsState()
    val plan by vm.plan.collectAsState()
    val armMarks by vm.armMarks.collectAsState()
    val mapToOdom by vm.mapToOdom.collectAsState()
    val locMarks by vm.locMarks.collectAsState()
    val furn by vm.furn.collectAsState()
    val goal by vm.goal.collectAsState()
    val objects by vm.objects.collectAsState()
    val photo by vm.photo.collectAsState()
    val fetch by vm.fetch.collectAsState()
    val fetchCard: @Composable () -> Unit = {
        FetchCard(objects, photo, fetch, connected, scene.objects.filter { it.kind == "table" }.mapNotNull { it.number }.distinct().sorted(),
            onScan = vm::requestScan, onFetch = vm::requestFetch)
    }
    val map: @Composable (Boolean) -> Unit = { fill ->
        // 자세는 odom 기준 → 실행기 지도(home 기준)에 맞춰 바꿔 그림
        MapCard(pose?.let(frame::apply), scene, live = connected && nowMs - poseAt < 2000,
            assign = status?.tableAssign ?: "", canAssign = connected,
            onAssign = vm::assignOne, onAssignAll = vm::assignAll, onAuto = vm::assignAuto,
            marks = (locMarks + marks + armMarks).mapNotNull { mk -> RosMsg.toOdom(mk.frame, mapToOdom, pose)?.let { mk.moved(it).moved(frame) } },
            plan = RosMsg.toOdom(plan.first, mapToOdom, pose)?.let { f -> plan.second.map { frame.apply(f.apply(it)) } } ?: emptyList(),
            goal = goal?.let(frame::apply), hasMapTf = mapToOdom != null, goalEnabled = true,
            onGoal = vm::sendGoal, onInitialPose = vm::sendInitialPose, onCancelGoal = vm::cancelGoal, fill = fill,
            scan = if (connected && nowMs - poseAt < 2000) scan else emptyList(),
            furn = furn, onRelearn = vm::relearnFurniture, onFurnConfirm = vm::confirmFurniture)
    }

    Column(Modifier.fillMaxSize().safeDrawingPadding()) {
        // 태블릿(가로 720dp 넘음)은 제목·연결 표시를 한 줄로 작게 (리드 11/23: 위쪽이 너무 큼)
        Header(conn, err, vm.bridge.currentUrl, compact = LocalConfiguration.current.screenWidthDp >= 720,
            arm = arm, armFresh = connected && nowMs - armAt < 3000, signalFresh = connected && nowMs - poseAt < 2000,
            loc = locSummary(loc, locAt, nowMs)) { showSettings = true }
        BoxWithConstraints(Modifier.weight(1f).fillMaxWidth()) {
            val wide = maxWidth >= 720.dp     // 갤럭시 탭 가로: 두 칸
            if (wide) {
                // 태블릿: 왼쪽 = 상태·주문·배달·말 (스크롤), 오른쪽 = 지도 (세로를 꽉 채우고 고정, 스크롤 안 됨)
                Row(Modifier.fillMaxSize().padding(horizontal = 20.dp), horizontalArrangement = Arrangement.spacedBy(20.dp)) {
                    Pane(Modifier.weight(0.42f)) {
                        StatusHero(status, statusAt, nowMs, connected, say.firstOrNull()?.substringAfter("  "), say, onHumanOk = vm::humanOk)
                        OrderCard(connected, scene.objects.filter { it.kind == "table" }, canHome = connected && (arm?.phase ?: "idle") == "idle",
                            onHome = vm::returnHome) { t, p, it -> vm.sendOrder(t, p, it) }
                        fetchCard()
                    }
                    Column(Modifier.weight(0.58f).fillMaxHeight().padding(top = 4.dp, bottom = 12.dp)) { map(true) }
                }
            } else {
                Pane(Modifier.fillMaxSize().padding(horizontal = 16.dp)) {
                    StatusHero(status, statusAt, nowMs, connected, say.firstOrNull()?.substringAfter("  "), say, onHumanOk = vm::humanOk)
                    map(false)
                    OrderCard(connected, scene.objects.filter { it.kind == "table" }, canHome = connected && (arm?.phase ?: "idle") == "idle",
                            onHome = vm::returnHome) { t, p, it -> vm.sendOrder(t, p, it) }
                    fetchCard()
                }
            }
        }
        StopArea(notice, connected) { vm.emergencyStop() }
    }

    if (showSettings) SettingsDialog(vm.host, vm.port, onDismiss = { showSettings = false },
        onClear = { vm.clearHistory(); showSettings = false }) { h, p ->
        vm.saveAndConnect(h, p); showSettings = false
    }
}

@Composable
private fun Pane(modifier: Modifier, content: @Composable ColumnScope.() -> Unit) {
    Column(
        modifier.verticalScroll(rememberScrollState()).padding(vertical = 12.dp),
        verticalArrangement = Arrangement.spacedBy(14.dp),
        content = content,
    )
}

// ───────────────────────── 위: 제목 + 연결 ─────────────────────────
@Composable
fun Header(conn: RosBridge.Conn, err: String?, url: String?, compact: Boolean = false,
           arm: ArmStatus? = null, armFresh: Boolean = false, signalFresh: Boolean = false,
           loc: Pair<String, Boolean?> = "모름" to null, onSettings: () -> Unit) {
    val (color, text) = when (conn) {
        RosBridge.Conn.CONNECTED -> Palette.Ok to "연결됨"
        RosBridge.Conn.CONNECTING -> Palette.Warn to "연결 중"
        RosBridge.Conn.DISCONNECTED -> Palette.Stop to if (url == null) "설정 필요" else "끊김 · 다시 붙는 중"
    }
    val dot by animateColorAsState(color, label = "dot")
    if (compact) {
        Column(Modifier.fillMaxWidth().padding(start = 20.dp, end = 4.dp, top = 2.dp)) {
            Row(verticalAlignment = Alignment.CenterVertically) {
                Text("LIMO 리모컨", fontSize = 17.sp, fontWeight = FontWeight.ExtraBold, color = MaterialTheme.colorScheme.onSurface)
                Spacer(Modifier.width(12.dp))
                Box(Modifier.size(8.dp).clip(CircleShape).background(dot))
                Spacer(Modifier.width(6.dp))
                Text(text, fontSize = 13.sp, fontWeight = FontWeight.SemiBold, color = dot)
                if (url != null) Text("  ${url.removePrefix("ws://")}", fontSize = 12.sp, color = MaterialTheme.colorScheme.onSurfaceVariant)
                if (conn != RosBridge.Conn.CONNECTED && err != null)
                    Text("  $err", fontSize = 12.sp, color = Palette.Stop, maxLines = 1, modifier = Modifier.weight(1f, fill = false))
                Spacer(Modifier.weight(1f))
                if (conn == RosBridge.Conn.CONNECTED) StatusChips(arm, armFresh, signalFresh, loc)
                IconButton(onClick = onSettings, modifier = Modifier.size(40.dp)) {
                    Icon(Icons.Filled.Settings, "연결 설정", tint = MaterialTheme.colorScheme.onSurfaceVariant)
                }
            }
        }
        return
    }
    Column(Modifier.fillMaxWidth().padding(start = 20.dp, end = 8.dp, top = 12.dp, bottom = 4.dp)) {
        Row(verticalAlignment = Alignment.CenterVertically) {
            Column(Modifier.weight(1f)) {
                Text("LIMO 리모컨", fontSize = 24.sp, fontWeight = FontWeight.ExtraBold, color = MaterialTheme.colorScheme.onSurface)
                Spacer(Modifier.height(6.dp))
                Row(
                    Modifier.clip(CircleShape).background(dot.copy(alpha = 0.13f)).padding(horizontal = 10.dp, vertical = 4.dp),
                    verticalAlignment = Alignment.CenterVertically,
                ) {
                    Box(Modifier.size(9.dp).clip(CircleShape).background(dot))
                    Spacer(Modifier.width(6.dp))
                    Text(text, fontSize = 13.sp, fontWeight = FontWeight.SemiBold, color = dot)
                    if (url != null) Text("  ${url.removePrefix("ws://")}", fontSize = 12.sp, color = MaterialTheme.colorScheme.onSurfaceVariant)
                }
            }
            IconButton(onClick = onSettings) {
                Icon(Icons.Filled.Settings, "연결 설정", tint = MaterialTheme.colorScheme.onSurfaceVariant)
            }
        }
        if (conn == RosBridge.Conn.CONNECTED) Row(Modifier.padding(top = 6.dp)) { StatusChips(arm, armFresh, signalFresh, loc) }
        if (conn != RosBridge.Conn.CONNECTED && err != null)
            Text(err, fontSize = 12.sp, color = Palette.Stop, modifier = Modifier.padding(top = 4.dp))
    }
}

/** 드론 앱 위쪽 줄처럼 늘 보이는 작은 상태: 위치 신호 · 단계 · 팔 (온도). 색 점 + 글자라 색만으로 구분하지 않음 */
@Composable
private fun StatusChips(arm: ArmStatus?, armFresh: Boolean, signalFresh: Boolean, loc: Pair<String, Boolean?>) {
    @Composable fun chip(label: String, value: String, color: Color) {
        Row(Modifier.padding(end = 8.dp).clip(CircleShape).background(color.copy(alpha = 0.13f)).padding(horizontal = 10.dp, vertical = 4.dp),
            verticalAlignment = Alignment.CenterVertically) {
            Box(Modifier.size(8.dp).clip(CircleShape).background(color))
            Spacer(Modifier.width(6.dp))
            Text("$label ", fontSize = 12.sp, color = MaterialTheme.colorScheme.onSurfaceVariant)
            Text(value, fontSize = 12.sp, fontWeight = FontWeight.Bold, color = MaterialTheme.colorScheme.onSurface)
        }
    }
    chip("위치 신호", if (signalFresh) "좋음" else "끊김", if (signalFresh) Palette.Ok else Palette.Stop)
    chip("위치 추정", loc.first, when (loc.second) { true -> Palette.Ok; false -> Palette.Stop; null -> Palette.Idle })
    val a = if (armFresh) arm else null
    chip("단계", a?.phaseKo ?: "모름", when (a?.phase) { "drive" -> Palette.Accent; "arm" -> Palette.Warn; null -> Palette.Idle; else -> Palette.Ok })
    val armText = a?.let { it.armKo + (it.tempMaxC?.let { t -> " · ${t}°C" } ?: "") } ?: "소식 없음"
    chip("팔", armText, when { a == null -> Palette.Stop; a.alarm -> Palette.Stop; a.busy -> Palette.Warn; else -> Palette.Ok })
}

// ───────────────────────── 진행 상태 (작은 카드) ─────────────────────────
@Composable
fun StatusHero(s: DemoStatus?, at: Long, now: Long, connected: Boolean, lastSay: String?, history: List<String> = emptyList(),
               onHumanOk: () -> Unit = {}) {
    var open by remember { mutableStateOf(false) }   // 누르면 LIMO 가 한 지난 말을 펼침 (아래 '한 말' 칸 대신, 리드 11/26)
    val state = s?.state ?: ""
    val base = when (state) {
        "running" -> Palette.Running
        "done" -> Palette.Ok
        "failed", "stopped" -> Palette.Stop
        else -> Palette.NavySoft
    }
    val c1 by animateColorAsState(base, label = "hero")
    val title = when {
        s == null -> "대기 중"
        state.isEmpty() -> "상태"
        else -> s.stateKo
    }
    val itemIdx = ITEMS.indexOfFirst { it.first == s?.item }
    val stepIdx = STEPS.indexOfFirst { it.first == s?.step }
    val progress = s?.fraction ?: when {
        state == "done" || s?.step == "home" -> 1f      // 복귀 = 물건은 다 놓음
        itemIdx < 0 -> 0f
        else -> (itemIdx * STEPS.size + (stepIdx.coerceAtLeast(0) + 1)).toFloat() / (ITEMS.size * STEPS.size)
    }
    val p by animateFloatAsState(progress, label = "progress")

    Box(
        Modifier.fillMaxWidth().shadow(10.dp, MaterialTheme.shapes.large, spotColor = c1)
            .clip(MaterialTheme.shapes.large)
            .background(Brush.linearGradient(listOf(c1, c1.copy(alpha = 0.78f).compositeOver(Palette.Navy))))
            .clickable(enabled = history.size > 1) { open = !open }
            .padding(horizontal = 16.dp, vertical = 12.dp),
    ) {
        // 작게: 한 줄(상태 + 물건·단계) + 진행 막대 + 물건 칩. 지도가 한 화면에 같이 보이게
        Column(verticalArrangement = Arrangement.spacedBy(8.dp)) {
            // LIMO 가 방금 한 말 (스피커로 나온 문장). 맨 위에 크게
            if (!lastSay.isNullOrEmpty()) Row(
                Modifier.fillMaxWidth().clip(RoundedCornerShape(12.dp)).background(Color.White.copy(alpha = 0.16f))
                    .padding(horizontal = 12.dp, vertical = 8.dp),
                verticalAlignment = Alignment.CenterVertically,
            ) {
                Text("💬", fontSize = 16.sp)
                Spacer(Modifier.width(8.dp))
                Text(lastSay, color = Color.White, fontSize = 16.sp, fontWeight = FontWeight.SemiBold, maxLines = 2,
                    modifier = Modifier.weight(1f))
                if (history.size > 1) Text(if (open) "접기 ▲" else "지난 말 ${history.size - 1} ▼", color = Color.White.copy(alpha = 0.8f), fontSize = 12.sp)
            }
            if (open) Column(verticalArrangement = Arrangement.spacedBy(2.dp), modifier = Modifier.padding(start = 6.dp)) {
                history.drop(1).take(12).forEach { line ->
                    Row {
                        Text(line.substringBefore("  "), color = Color.White.copy(alpha = 0.6f), fontSize = 12.sp)
                        Spacer(Modifier.width(8.dp))
                        Text(line.substringAfter("  "), color = Color.White.copy(alpha = 0.9f), fontSize = 13.sp)
                    }
                }
            }
            Row(verticalAlignment = Alignment.CenterVertically) {
                Text(title, color = Color.White, fontSize = 22.sp, fontWeight = FontWeight.ExtraBold)
                val sub = listOfNotNull(
                    s?.itemKo?.takeIf { it.isNotEmpty() },
                    s?.stepKo?.takeIf { it.isNotEmpty() },
                ).joinToString(" · ")
                Spacer(Modifier.width(12.dp))
                Text(sub.ifEmpty { if (s == null) "주문을 기다려요" else "" }, color = Color.White.copy(alpha = 0.9f),
                    fontSize = 15.sp, fontWeight = FontWeight.SemiBold, maxLines = 1, modifier = Modifier.weight(1f))
            }
            if (!s?.message.isNullOrEmpty()) Text(s!!.message, color = Color.White.copy(alpha = 0.9f), fontSize = 13.sp, maxLines = 1)
            // 12/11: 앞 주문이 물건을 든 채 끝났으면, 사람이 받고 누른다 → 팔 기억·잠금이 풀려 다음 주문이 다시 집는다
            if (s?.held == true) Button(onClick = onHumanOk, enabled = connected, modifier = Modifier.fillMaxWidth(),
                colors = ButtonDefaults.buttonColors(containerColor = Color.White, contentColor = Palette.Stop)) {
                Text("손으로 받았어요 (LIMO 가 든 물건)", fontSize = 15.sp, fontWeight = FontWeight.Bold)
            }
            LinearProgressIndicator(
                progress = { p },
                modifier = Modifier.fillMaxWidth().height(6.dp).clip(CircleShape),
                color = Color.White,
                trackColor = Color.White.copy(alpha = 0.22f),
                drawStopIndicator = {},
            )
            val ago = (now - at) / 1000
            if (connected && state == "running" && ago > 5 && s?.heartbeat != false)
                Row(
                    Modifier.clip(RoundedCornerShape(10.dp)).background(Color.White).padding(horizontal = 10.dp, vertical = 6.dp),
                    verticalAlignment = Alignment.CenterVertically,
                ) {
                    Icon(Icons.Filled.Warning, null, tint = Palette.Stop, modifier = Modifier.size(16.dp))
                    Spacer(Modifier.width(6.dp))
                    Text("상태가 ${ago}초째 안 옵니다", color = Palette.Stop, fontSize = 13.sp, fontWeight = FontWeight.SemiBold)
                }
        }
    }
}

private fun Color.compositeOver(bg: Color): Color {
    val a = alpha
    return Color(red * a + bg.red * (1 - a), green * a + bg.green * (1 - a), blue * a + bg.blue * (1 - a), 1f)
}

// ───────────────────────── 주문 ─────────────────────────
@Composable
fun OrderCard(enabled: Boolean, tables: List<SceneObject>, canHome: Boolean = false, onHome: () -> Unit = {},
              onSend: (Int, Int, Set<String>) -> Unit) {
    var table by remember { mutableIntStateOf(1) }
    // 가져올 물건 (게임 주문표처럼 아이콘 칸을 켜고 끔). 처음엔 네 개 모두
    var items by remember { mutableStateOf(Topics.ITEMS.map { it.key }.toSet()) }
    var people by remember { mutableIntStateOf(1) }   // 실행기는 지금 1번 식탁 1명만 (다른 주문은 거절하고 이유를 상태로 알림)
    // 지도(scene)에 번호 붙은 식탁이 오면 그 번호만 고를 수 있다 (두 개를 붙이면 큰 번호가 없어짐).
    // 아직 scene 이 없으면 기본 지도대로 1~2 번 모두.
    val numbered = tables.filter { it.number != null }
    val tableOk = { t: Int -> numbered.isEmpty() || numbered.any { it.number == t } }
    if (!tableOk(table)) (1..Topics.MAX_TABLE).firstOrNull(tableOk)?.let { table = it }
    SectionCard("새 주문") {
        Label("테이블")
        Row(horizontalArrangement = Arrangement.spacedBy(10.dp)) {
            (1..Topics.MAX_TABLE).forEach { t ->
                val merged = numbered.firstOrNull { it.number == t }?.merged == true
                SelectTile(selected = t == table, modifier = Modifier.weight(1f), enabled = tableOk(t), onClick = { table = t }) { sel ->
                    Text("$t", fontSize = 24.sp, fontWeight = FontWeight.ExtraBold, color = tileText(sel))
                    Text(if (!tableOk(t)) "합쳐져 없음" else if (merged) "번 (합쳐짐)" else "번 테이블",
                        fontSize = 12.sp, color = tileText(sel).copy(alpha = 0.8f))
                }
            }
        }
        Label("인원")
        Row(horizontalArrangement = Arrangement.spacedBy(10.dp)) {
            Topics.PEOPLE.forEach { n ->
                SelectTile(selected = n == people, modifier = Modifier.weight(1f), onClick = { people = n }) { sel ->
                    Row { repeat(n) { Icon(Icons.Filled.Person, null, tint = tileText(sel), modifier = Modifier.size(26.dp)) } }
                    Text("${n}명", fontSize = 15.sp, fontWeight = FontWeight.Bold, color = tileText(sel))
                }
            }
        }
        Row(verticalAlignment = Alignment.CenterVertically) {
            Label("가져올 물건")
            Spacer(Modifier.weight(1f))
            val all = items.size == Topics.ITEMS.size
            TextButton(onClick = { items = if (all) setOf(Topics.ITEMS.first().key) else Topics.ITEMS.map { it.key }.toSet() }) {
                Text(if (all) "하나만" else "모두", fontSize = 13.sp)
            }
        }
        Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
            Topics.ITEMS.forEach { it0 ->
                val on = it0.key in items
                SelectTile(selected = on, modifier = Modifier.weight(1f),
                    // 마지막 하나는 끌 수 없음 (빈 주문 방지)
                    onClick = { items = if (on) (if (items.size > 1) items - it0.key else items) else items + it0.key }) { sel ->
                    Text(it0.icon, fontSize = 26.sp, modifier = Modifier.alpha(if (sel) 1f else 0.45f))
                    Text(it0.ko, fontSize = 13.sp, fontWeight = FontWeight.Bold, color = tileText(sel))
                }
            }
        }
        Text("왕복 ${items.size * people}번 (자리 ${people}개 × 물건 ${items.size}개)", fontSize = 13.sp,
            color = MaterialTheme.colorScheme.onSurfaceVariant)
        Spacer(Modifier.height(2.dp))
        // 드론 이륙처럼 밀어서 출발 (실수로 눌러 움직이지 않게). 확인 창 대신
        SlideToConfirm(
            text = "밀어서 ${Topics.orderText(table, people)} 세팅 · ${Topics.itemsKo(items)}",
            enabled = enabled,
        ) { onSend(table, people, items) }
        if (!enabled) Text("LIMO 와 연결되면 보낼 수 있어요", fontSize = 13.sp, color = MaterialTheme.colorScheme.onSurfaceVariant,
            modifier = Modifier.align(Alignment.CenterHorizontally))
        // 드론의 '홈으로' 같은 원 터치 복귀. 주문을 하는 중(주행·팔 작업)에는 끔
        OutlinedButton(onClick = onHome, enabled = canHome, modifier = Modifier.fillMaxWidth().height(48.dp),
            shape = MaterialTheme.shapes.medium) {
            Icon(Icons.Filled.Home, null, modifier = Modifier.size(20.dp))
            Spacer(Modifier.width(8.dp))
            Text(if (canHome || !enabled) "출발 자리로 복귀" else "주문 하는 중에는 복귀 못 함", fontSize = 15.sp, fontWeight = FontWeight.Bold)
        }
    }
}

/** 밀어서 확인: 동그라미를 오른쪽 끝(90 %)까지 끌면 onConfirm, 놓으면 제자리로 돌아감 */
@Composable
fun SlideToConfirm(text: String, enabled: Boolean, onConfirm: () -> Unit) {
    val scope = rememberCoroutineScope()
    val x = remember { Animatable(0f) }
    var width by remember { mutableIntStateOf(0) }
    val knob = 50.dp
    val knobPx = with(androidx.compose.ui.platform.LocalDensity.current) { knob.toPx() }
    val max = (width - knobPx - 8f).coerceAtLeast(1f)
    Box(
        Modifier.fillMaxWidth().height(58.dp).clip(CircleShape)
            .background(if (enabled) Palette.Accent.copy(alpha = 0.18f + 0.5f * (x.value / max)) else MaterialTheme.colorScheme.surfaceVariant)
            .onSizeChanged { width = it.width }
            .alpha(if (enabled) 1f else 0.5f),
        contentAlignment = Alignment.CenterStart,
    ) {
        Text(text, fontSize = 15.sp, fontWeight = FontWeight.Bold, maxLines = 1,
            color = if (enabled) MaterialTheme.colorScheme.onSurface else MaterialTheme.colorScheme.onSurfaceVariant,
            modifier = Modifier.fillMaxWidth().padding(start = knob + 16.dp, end = 12.dp).alpha(1f - 0.7f * (x.value / max)))
        Box(
            Modifier.offset { IntOffset((4f + x.value).roundToInt(), 0) }.size(knob).clip(CircleShape)
                .background(if (enabled) Palette.Accent else MaterialTheme.colorScheme.outline)
                .pointerInput(enabled, max) {
                    if (!enabled) return@pointerInput
                    detectHorizontalDragGestures(
                        onDragEnd = {
                            scope.launch {
                                if (x.value >= max * 0.9f) { x.snapTo(max); onConfirm() }
                                x.animateTo(0f)
                            }
                        },
                        onDragCancel = { scope.launch { x.animateTo(0f) } },
                    ) { change, d -> change.consume(); scope.launch { x.snapTo((x.value + d).coerceIn(0f, max)) } }
                },
            contentAlignment = Alignment.Center,
        ) { Icon(Icons.Filled.Send, "밀어서 보내기", tint = Color.White, modifier = Modifier.size(22.dp)) }
    }
}

@Composable
private fun tileText(selected: Boolean) = if (selected) MaterialTheme.colorScheme.onPrimary else MaterialTheme.colorScheme.onSurface

@Composable
private fun SelectTile(selected: Boolean, modifier: Modifier, enabled: Boolean = true, onClick: () -> Unit,
                       content: @Composable ColumnScope.(Boolean) -> Unit) {
    val bg by animateColorAsState(if (selected) MaterialTheme.colorScheme.primary else MaterialTheme.colorScheme.surfaceVariant, label = "tile")
    Column(
        modifier.height(68.dp).clip(MaterialTheme.shapes.medium).background(bg)
            .border(if (selected) 0.dp else 1.dp, MaterialTheme.colorScheme.outline, MaterialTheme.shapes.medium)
            .alpha(if (enabled) 1f else 0.35f)
            .clickable(enabled = enabled, onClick = onClick),
        horizontalAlignment = Alignment.CenterHorizontally,
        verticalArrangement = Arrangement.Center,
    ) { content(selected) }
}

// ───────────────────────── 음성 안내 ─────────────────────────
@Composable
fun SayCard(lines: List<String>) {
    SectionCard("LIMO 가 한 말") {
        if (lines.isEmpty()) {
            Text("아직 없어요", color = MaterialTheme.colorScheme.onSurfaceVariant, fontSize = 14.sp)
        } else {
            lines.forEachIndexed { i, line ->
                val time = line.substringBefore("  ")
                val text = line.substringAfter("  ")
                Row(verticalAlignment = Alignment.Top) {
                    Box(
                        Modifier.clip(RoundedCornerShape(topStart = 4.dp, topEnd = 16.dp, bottomEnd = 16.dp, bottomStart = 16.dp))
                            .background(if (i == 0) Palette.Accent.copy(alpha = 0.15f) else MaterialTheme.colorScheme.surfaceVariant)
                            .padding(horizontal = 14.dp, vertical = 9.dp)
                            .weight(1f, fill = false),
                    ) { Text(text, fontSize = 15.sp, color = MaterialTheme.colorScheme.onSurface) }
                    Spacer(Modifier.width(8.dp))
                    Text(time, fontSize = 11.sp, color = MaterialTheme.colorScheme.onSurfaceVariant, modifier = Modifier.padding(top = 10.dp))
                }
            }
        }
    }
}

// ───────────────────────── 공통 카드 ─────────────────────────
@Composable
private fun SectionCard(title: String, content: @Composable ColumnScope.() -> Unit) = SectionCardPublic(title, null, content = content)

@Composable
fun SectionCardPublic(title: String, trailing: (@Composable () -> Unit)? = null, modifier: Modifier = Modifier,
                      content: @Composable ColumnScope.() -> Unit) {
    Surface(
        modifier.fillMaxWidth(),
        shape = MaterialTheme.shapes.large,
        color = MaterialTheme.colorScheme.surface,
        border = BorderStroke(1.dp, MaterialTheme.colorScheme.outline.copy(alpha = 0.6f)),
        shadowElevation = 2.dp,
    ) {
        Column(Modifier.fillMaxSize().padding(18.dp), verticalArrangement = Arrangement.spacedBy(10.dp)) {
            Row(verticalAlignment = Alignment.CenterVertically) {
                Text(title, fontSize = 18.sp, fontWeight = FontWeight.ExtraBold, color = MaterialTheme.colorScheme.onSurface,
                    modifier = Modifier.weight(1f))
                trailing?.invoke()
            }
            content()
        }
    }
}

@Composable
private fun Label(text: String) =
    Text(text, fontSize = 13.sp, fontWeight = FontWeight.SemiBold, color = MaterialTheme.colorScheme.onSurfaceVariant)

// ───────────────────────── 아래: 비상 정지 (항상 보임) ─────────────────────────
@Composable
fun StopArea(notice: String?, connected: Boolean, onStop: () -> Unit) {
    Column(
        Modifier.fillMaxWidth().background(MaterialTheme.colorScheme.background).padding(horizontal = 16.dp, vertical = 10.dp),
        verticalArrangement = Arrangement.spacedBy(8.dp),
    ) {
        AnimatedVisibility(notice != null, enter = fadeIn(), exit = fadeOut()) {
            val bad = notice?.contains("못") == true
            Text(
                notice ?: "",
                Modifier.fillMaxWidth().clip(RoundedCornerShape(12.dp))
                    .background(if (bad) Palette.Stop.copy(alpha = 0.12f) else MaterialTheme.colorScheme.surfaceVariant)
                    .padding(horizontal = 14.dp, vertical = 8.dp),
                color = if (bad) Palette.Stop else MaterialTheme.colorScheme.onSurfaceVariant,
                fontSize = 14.sp, fontWeight = if (bad) FontWeight.Bold else FontWeight.Medium,
            )
        }
        // 확인 창 없이 바로 보낸다. 끊겨 있어도 눌리게 두고(눌렀는데 아무 반응 없는 것보다), 못 보냈다고 알린다.
        Button(
            onClick = onStop,
            modifier = Modifier.fillMaxWidth().height(92.dp).shadow(12.dp, MaterialTheme.shapes.large, spotColor = Palette.Stop),
            shape = MaterialTheme.shapes.large,
            colors = ButtonDefaults.buttonColors(containerColor = Palette.Stop, contentColor = Color.White),
        ) {
            Icon(Icons.Filled.Warning, null, modifier = Modifier.size(34.dp))
            Spacer(Modifier.width(12.dp))
            Column {
                Text("비상 정지", fontSize = 30.sp, fontWeight = FontWeight.Black)
                Text(if (!connected) "연결 끊김 — LIMO 본체 정지 버튼을 쓰세요" else "LIMO 본체 정지 버튼도 있어요",
                    fontSize = 12.sp, color = Color.White.copy(alpha = 0.9f))
            }
        }
    }
}

// ───────────────────────── 연결 설정 ─────────────────────────
@Composable
fun SettingsDialog(host0: String, port0: Int, onDismiss: () -> Unit, onClear: () -> Unit = {}, onSave: (String, Int) -> Unit) {
    var host by remember { mutableStateOf(host0) }
    var port by remember { mutableStateOf(port0.toString()) }
    val p = port.toIntOrNull()
    val ok = host.isNotBlank() && p != null && p in 1..65535
    AlertDialog(
        onDismissRequest = onDismiss,
        title = { Text("연결 설정", fontWeight = FontWeight.Bold) },
        text = {
            Column(verticalArrangement = Arrangement.spacedBy(10.dp)) {
                OutlinedTextField(host, { host = it }, label = { Text("LIMO 주소 (IP)") }, placeholder = { Text("예: 192.168.0.10") },
                    singleLine = true, keyboardOptions = KeyboardOptions(keyboardType = KeyboardType.Uri), modifier = Modifier.fillMaxWidth())
                OutlinedTextField(port, { port = it.filter(Char::isDigit) }, label = { Text("포트") },
                    supportingText = { Text("앱 전용 rosbridge, 기본 ${Topics.DEFAULT_PORT}") },
                    singleLine = true, keyboardOptions = KeyboardOptions(keyboardType = KeyboardType.Number), modifier = Modifier.fillMaxWidth())
                Text("휴대폰이 LIMO 와 같은 와이파이(또는 Tailscale)에 연결돼 있어야 합니다.", fontSize = 13.sp,
                    color = MaterialTheme.colorScheme.onSurfaceVariant)
                val ctx = androidx.compose.ui.platform.LocalContext.current
                val ver = remember { runCatching { ctx.packageManager.getPackageInfo(ctx.packageName, 0).versionName }.getOrNull() ?: "?" }
                OutlinedButton(onClick = onClear, modifier = Modifier.fillMaxWidth()) {
                    Text("기록 지우기 (지난 말·지도 표시·사진)")
                }
                Text("앱 판 $ver", fontSize = 12.sp, color = MaterialTheme.colorScheme.onSurfaceVariant)
            }
        },
        confirmButton = { Button(onClick = { onSave(host, p!!) }, enabled = ok) { Text("저장하고 연결") } },
        dismissButton = { TextButton(onClick = onDismiss) { Text("닫기") } },
    )
}
