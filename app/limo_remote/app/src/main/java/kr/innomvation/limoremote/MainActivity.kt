package kr.innomvation.limoremote

import android.os.Bundle
import android.view.WindowManager
import androidx.activity.ComponentActivity
import androidx.activity.compose.setContent
import androidx.activity.viewModels
import androidx.compose.foundation.background
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.safeDrawingPadding
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.shape.CircleShape
import androidx.compose.foundation.text.KeyboardOptions
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.AlertDialog
import androidx.compose.material3.Button
import androidx.compose.material3.ButtonDefaults
import androidx.compose.material3.Card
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
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.text.input.KeyboardType
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import kotlinx.coroutines.delay

class MainActivity : ComponentActivity() {
    private val vm: RemoteViewModel by viewModels()

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        window.addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON)   // 시연 중 화면이 꺼져 정지 버튼이 사라지지 않게
        setContent { MaterialTheme { Surface(Modifier.fillMaxSize()) { RemoteScreen(vm) } } }
    }
}

private val RED = Color(0xFFC62828)
private val GREEN = Color(0xFF2E7D32)
private val AMBER = Color(0xFFF9A825)

@Composable
fun RemoteScreen(vm: RemoteViewModel) {
    val conn by vm.bridge.conn.collectAsState()
    val err by vm.bridge.error.collectAsState()
    val status by vm.status.collectAsState()
    val statusAt by vm.statusAt.collectAsState()
    val say by vm.say.collectAsState()
    val notice by vm.notice.collectAsState()
    var showSettings by remember { mutableStateOf(vm.host.isBlank()) }
    var nowMs by remember { mutableLongStateOf(System.currentTimeMillis()) }
    LaunchedEffect(Unit) { while (true) { delay(1000); nowMs = System.currentTimeMillis() } }

    Column(Modifier.fillMaxSize().safeDrawingPadding()) {
        ConnectionBar(conn, err, vm.bridge.currentUrl) { showSettings = true }
        Column(
            Modifier.weight(1f).fillMaxWidth().verticalScroll(rememberScrollState()).padding(16.dp),
            verticalArrangement = Arrangement.spacedBy(12.dp),
        ) {
            OrderCard(enabled = conn == RosBridge.Conn.CONNECTED) { t, p -> vm.sendOrder(t, p) }
            StatusCard(status, statusAt, nowMs, conn == RosBridge.Conn.CONNECTED)
            SayCard(say)
        }
        notice?.let {
            Text(it, Modifier.fillMaxWidth().padding(horizontal = 16.dp, vertical = 4.dp),
                color = if (it.contains("못")) RED else Color.DarkGray, fontSize = 15.sp)
        }
        // 비상 정지: 스크롤과 상관없이 항상 화면 아래에 보인다. 확인 창 없이 바로 보낸다.
        Button(
            onClick = { vm.emergencyStop() },
            modifier = Modifier.fillMaxWidth().height(110.dp).padding(12.dp),
            colors = ButtonDefaults.buttonColors(containerColor = RED),
        ) { Text("비상 정지", fontSize = 34.sp, fontWeight = FontWeight.Bold) }
    }

    if (showSettings) SettingsDialog(vm.host, vm.port, onDismiss = { showSettings = false }) { h, p ->
        vm.saveAndConnect(h, p); showSettings = false
    }
}

@Composable
fun ConnectionBar(conn: RosBridge.Conn, err: String?, url: String?, onSettings: () -> Unit) {
    val (color, text) = when (conn) {
        RosBridge.Conn.CONNECTED -> GREEN to "연결됨"
        RosBridge.Conn.CONNECTING -> AMBER to "연결 중…"
        RosBridge.Conn.DISCONNECTED -> RED to if (url == null) "설정 필요" else "끊김 (다시 붙는 중)"
    }
    Row(Modifier.fillMaxWidth().background(Color(0xFFF2F2F2)).padding(12.dp), verticalAlignment = Alignment.CenterVertically) {
        Box(Modifier.size(16.dp).background(color, CircleShape))
        Spacer(Modifier.size(10.dp))
        Column(Modifier.weight(1f)) {
            Text(text, fontWeight = FontWeight.Bold, fontSize = 18.sp)
            Text(url ?: "LIMO 주소를 넣어 주세요", fontSize = 13.sp, color = Color.Gray)
            if (conn != RosBridge.Conn.CONNECTED && err != null) Text(err, fontSize = 12.sp, color = RED)
        }
        OutlinedButton(onClick = onSettings) { Text("연결 설정") }
    }
}

@Composable
fun OrderCard(enabled: Boolean, onSend: (Int, Int) -> Unit) {
    var table by remember { mutableIntStateOf(1) }
    var people by remember { mutableIntStateOf(2) }
    var confirm by remember { mutableStateOf(false) }
    Card(Modifier.fillMaxWidth()) {
        Column(Modifier.padding(16.dp), verticalArrangement = Arrangement.spacedBy(10.dp)) {
            Text("주문", fontSize = 20.sp, fontWeight = FontWeight.Bold)
            Text("테이블")
            Choice(listOf(1, 2, 3), table, { "${it}번" }) { table = it }
            Text("인원")
            Choice(listOf(1, 2), people, { "${it}명" }) { people = it }
            Button(onClick = { confirm = true }, enabled = enabled, modifier = Modifier.fillMaxWidth().height(56.dp)) {
                Text("${Topics.orderText(table, people)} 세팅 보내기", fontSize = 18.sp)
            }
            if (!enabled) Text("연결돼야 보낼 수 있습니다", color = Color.Gray, fontSize = 13.sp)
        }
    }
    if (confirm) AlertDialog(
        onDismissRequest = { confirm = false },
        title = { Text("주문 확인") },
        text = { Text("\"${Topics.orderText(table, people)}\" 세팅을 LIMO 에 보낼까요?\n보내면 LIMO 가 움직이기 시작합니다.") },
        confirmButton = { TextButton(onClick = { onSend(table, people); confirm = false }) { Text("보내기") } },
        dismissButton = { TextButton(onClick = { confirm = false }) { Text("취소") } },
    )
}

@Composable
fun Choice(values: List<Int>, selected: Int, label: (Int) -> String, onPick: (Int) -> Unit) {
    Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
        values.forEach { v ->
            if (v == selected) Button(onClick = { onPick(v) }, Modifier.weight(1f).height(52.dp)) { Text(label(v), fontSize = 18.sp) }
            else OutlinedButton(onClick = { onPick(v) }, Modifier.weight(1f).height(52.dp)) { Text(label(v), fontSize = 18.sp) }
        }
    }
}

@Composable
fun StatusCard(s: DemoStatus?, at: Long, now: Long, connected: Boolean) {
    Card(Modifier.fillMaxWidth()) {
        Column(Modifier.padding(16.dp), verticalArrangement = Arrangement.spacedBy(6.dp)) {
            Text("진행 상태", fontSize = 20.sp, fontWeight = FontWeight.Bold)
            if (s == null) {
                Text("아직 받은 상태가 없습니다", color = Color.Gray)
            } else {
                val color = when (s.state) { "done" -> GREEN; "failed", "stopped" -> RED; else -> Color.Unspecified }
                if (s.state.isNotEmpty()) Text(s.stateKo, fontSize = 26.sp, fontWeight = FontWeight.Bold, color = color)
                if (s.step.isNotEmpty()) Text("단계: ${s.stepKo}", fontSize = 18.sp)
                if (s.item.isNotEmpty()) Text("물건: ${s.itemKo}", fontSize = 18.sp)
                if (s.result.isNotEmpty()) Text("결과: ${if (s.result == "ok") "성공" else if (s.result == "fail") "실패" else s.result}", fontSize = 18.sp)
                if (s.message.isNotEmpty()) Text(s.message, fontSize = 16.sp)
                val ago = (now - at) / 1000
                if (connected && s.state == "running" && ago > 5) Text("상태가 ${ago}초째 안 옵니다", color = RED)
            }
        }
    }
}

@Composable
fun SayCard(lines: List<String>) {
    Card(Modifier.fillMaxWidth()) {
        Column(Modifier.padding(16.dp), verticalArrangement = Arrangement.spacedBy(4.dp)) {
            Text("음성 안내", fontSize = 20.sp, fontWeight = FontWeight.Bold)
            if (lines.isEmpty()) Text("아직 없습니다", color = Color.Gray)
            lines.forEach { Text(it, fontSize = 15.sp) }
        }
    }
}

@Composable
fun SettingsDialog(host0: String, port0: Int, onDismiss: () -> Unit, onSave: (String, Int) -> Unit) {
    var host by remember { mutableStateOf(host0) }
    var port by remember { mutableStateOf(port0.toString()) }
    val p = port.toIntOrNull()
    val ok = host.isNotBlank() && p != null && p in 1..65535
    AlertDialog(
        onDismissRequest = onDismiss,
        title = { Text("연결 설정") },
        text = {
            Column(verticalArrangement = Arrangement.spacedBy(8.dp)) {
                OutlinedTextField(host, { host = it }, label = { Text("LIMO IP (예: 192.168.0.10)") }, singleLine = true,
                    keyboardOptions = KeyboardOptions(keyboardType = KeyboardType.Uri))
                OutlinedTextField(port, { port = it.filter(Char::isDigit) }, label = { Text("포트 (앱 전용 rosbridge, 기본 ${Topics.DEFAULT_PORT})") },
                    singleLine = true, keyboardOptions = KeyboardOptions(keyboardType = KeyboardType.Number))
                Text("LIMO 와 같은 와이파이에 연결돼 있어야 합니다.", fontSize = 13.sp, color = Color.Gray)
            }
        },
        confirmButton = { TextButton(onClick = { onSave(host, p!!) }, enabled = ok) { Text("저장하고 연결") } },
        dismissButton = { TextButton(onClick = onDismiss) { Text("닫기") } },
    )
}
