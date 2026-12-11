package kr.innomvation.limoremote

import android.app.Application
import android.content.Context
import androidx.lifecycle.AndroidViewModel
import androidx.lifecycle.viewModelScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.delay
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.launch
import org.json.JSONObject
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale

class RemoteViewModel(app: Application) : AndroidViewModel(app) {
    private val prefs = app.getSharedPreferences("limo_remote", Context.MODE_PRIVATE)
    val bridge = RosBridge(viewModelScope)

    private val _status = MutableStateFlow<DemoStatus?>(null)
    val status: StateFlow<DemoStatus?> = _status
    /** 가구 다시 찾기 상태 (/ts/furniture/status): state = relearning | proposal | saved | cancelled | rejected | error … */
    data class FurnStatus(val state: String, val message: String, val proposalId: String)
    private val _furn = MutableStateFlow<FurnStatus?>(null)
    val furn: StateFlow<FurnStatus?> = _furn
    private val btProgress = BtProgress()                 // BT /ts/status 문장을 진행 카드로 (BtStatus.kt)
    private val _statusAt = MutableStateFlow(0L)           // 마지막 상태를 받은 시각 (ms)
    val statusAt: StateFlow<Long> = _statusAt
    private val _loc = MutableStateFlow<LocState?>(null)
    val loc: StateFlow<LocState?> = _loc
    private val _locChangedAt = MutableStateFlow(0L)   // seq 가 바뀐 (= 위치를 새로 고친) 마지막 때
    val locChangedAt: StateFlow<Long> = _locChangedAt
    private val _arm = MutableStateFlow<ArmStatus?>(null)
    val arm: StateFlow<ArmStatus?> = _arm
    private val _armAt = MutableStateFlow(0L)
    val armAt: StateFlow<Long> = _armAt
    private val _say = MutableStateFlow<List<String>>(emptyList())
    val say: StateFlow<List<String>> = _say
    private val _pose = MutableStateFlow<Pose2?>(null)
    val pose: StateFlow<Pose2?> = _pose
    private val _poseAt = MutableStateFlow(0L)
    val poseAt: StateFlow<Long> = _poseAt
    private val _scan = MutableStateFlow<List<Pair<Float, Float>>>(emptyList())   // 마지막 라이다 점 (LIMO 기준 x 앞, y 왼쪽)
    val scan: StateFlow<List<Pair<Float, Float>>> = _scan
    private val _frame = MutableStateFlow(Frame2())   // odom → home (scene.robot 이 오면 맞춤)
    val frame: StateFlow<Frame2> = _frame
    private val _scene = MutableStateFlow(Scene())
    val scene: StateFlow<Scene> = _scene

    private val _marks = MutableStateFlow<List<Mark>>(emptyList())   // RViz 표시용 도형 (odom 틀)
    val marks: StateFlow<List<Mark>> = _marks
    private val _plan = MutableStateFlow<Pair<String, List<Pose2>>>("map" to emptyList())   // RViz 이동 경로 /plan (틀 이름, 점들)
    val plan: StateFlow<Pair<String, List<Pose2>>> = _plan
    private val _mapToOdom = MutableStateFlow<Frame2?>(null)   // TF map→odom (위치 추정 노드)
    val mapToOdom: StateFlow<Frame2?> = _mapToOdom
    private val _locMarks = MutableStateFlow<List<Mark>>(emptyList())   // 위치 추정 노드가 아는 가구
    val locMarks: StateFlow<List<Mark>> = _locMarks
    private val _goal = MutableStateFlow<Pose2?>(null)   // 앱이 보낸 목표 (odom 기준). 끝나거나 취소하면 지움
    val goal: StateFlow<Pose2?> = _goal
    private val _objects = MutableStateFlow(ArmObjects())          // 식기함 물체 목록
    val objects: StateFlow<ArmObjects> = _objects
    private val _photo = MutableStateFlow<Pair<String, ByteArray>?>(null)   // (사진 이름, jpeg)
    val photo: StateFlow<Pair<String, ByteArray>?> = _photo
    private val _fetch = MutableStateFlow<FetchStatus?>(null)      // 이 앱이 보낸 요청의 마지막 상태
    val fetch: StateFlow<FetchStatus?> = _fetch
    private var myReq = ""
    private var lastNav = ""
    private var myCmd = ""
    private val _armMarks = MutableStateFlow<List<Mark>>(emptyList())   // 식기 도형 (팔 세션)
    val armMarks: StateFlow<List<Mark>> = _armMarks

    private val _notice = MutableStateFlow<String?>(null)   // 화면 아래 한 줄 알림 (보냄·실패)
    val notice: StateFlow<String?> = _notice

    var host: String
        get() = prefs.getString("host", "") ?: ""
        private set(v) { prefs.edit().putString("host", v).apply() }
    var port: Int
        get() = prefs.getInt("port", Topics.DEFAULT_PORT)
        private set(v) { prefs.edit().putInt("port", v).apply() }

    init {
        bridge.advertise(Topics.ORDER, Topics.STRING)
        bridge.advertise(Topics.STOP, Topics.EMPTY)
        bridge.advertise(Topics.ASSIGN, Topics.STRING)
        bridge.advertise(Topics.NAV_GOAL, Topics.POSE_STAMPED)
        bridge.advertise(Topics.FETCH, Topics.STRING)
        bridge.advertise(Topics.INITIAL_POSE, Topics.POSE_COV_STAMPED)
        bridge.subscribe(Topics.STATUS, Topics.STRING) { m ->
            val st = DemoStatus.parse(m.optString("data"))
            val prev = _status.value
            // 살아 있음 = seq 가 늘었을 때 (같은 내용 반복과 끊김을 가림). seq 가 없으면 받을 때마다
            if (st.seq < 0 || prev == null || st.seq != prev.seq) _statusAt.value = System.currentTimeMillis()
            _status.value = st
        }
        bridge.advertise(Topics.HUMAN_OK, Topics.STRING)
        bridge.advertise(Topics.FURN_RELEARN, Topics.STRING)
        bridge.advertise(Topics.FURN_CONFIRM, Topics.STRING)
        bridge.subscribe(Topics.FURN_STATUS, Topics.STRING) { m ->
            val o = try { JSONObject(m.optString("data")) } catch (e: Exception) { return@subscribe }
            _furn.value = FurnStatus(o.optString("state"), o.optString("message"), if (o.isNull("proposal_id")) "" else o.optString("proposal_id"))
        }
        // 12/11: BT 진행 문장 (/ts/status). 11/26 부터 주문은 BT 가 처리하고 /ts/demo/status 를 내는 실행기는 없다
        bridge.subscribe(Topics.BT_STATUS, Topics.STRING) { m ->
            _status.value = btProgress.feed(m.optString("data"))
            _statusAt.value = System.currentTimeMillis()
        }
        bridge.subscribe(Topics.LOC_STATE, Topics.STRING, throttleMs = 500) { m ->
            LocState.parse(m.optString("data"))?.let {
                if (it.seq != _loc.value?.seq || it.source != _loc.value?.source) _locChangedAt.value = System.currentTimeMillis()
                _loc.value = it
            }
        }
        bridge.subscribe(Topics.ARM_STATUS, Topics.STRING, throttleMs = 500) { m ->
            ArmStatus.parse(m.optString("data"))?.let { _arm.value = it; _armAt.value = System.currentTimeMillis() }
        }
        bridge.subscribe(Topics.SAY, Topics.STRING) { m ->
            _say.value = (listOf("${now()}  ${m.optString("data")}") + _say.value).take(30)
        }
        // 지도: 와이파이·Jetson 부하를 줄이려 자세 5 Hz, 라이다 2 Hz 로만 받는다 (rosbridge throttle_rate)
        bridge.subscribe(Topics.POSE, Topics.ODOM, throttleMs = 200) { m ->
            val p = RosMsg.pose(m) ?: return@subscribe
            _pose.value = p
            _poseAt.value = System.currentTimeMillis()
        }
        // 라이다(/scan): 지도에 옅은 점으로 (리드 11/25: 태블릿에서도 라이다를 보게). 2 Hz, 세 빔에 하나만 (와이파이 부담)
        bridge.subscribe(Topics.SCAN, Topics.LASER, throttleMs = 500) { m -> _scan.value = RosMsg.scanPoints(m, step = 3) }
        bridge.subscribe(Topics.SCENE, Topics.STRING, throttleMs = 500) { m ->
            val sc = Scene.parse(m.optString("data")) ?: return@subscribe
            _scene.value = sc
            val o = _pose.value
            if (sc.robot != null && o != null) _frame.value = Frame2.between(o, sc.robot)
        }
        // 보낸 목표에 닿으면 (15 cm 안) 목표 표시를 지움
        viewModelScope.launch {
            _pose.collect { p ->
                val g = _goal.value ?: return@collect
                if (p != null && Math.hypot(p.x - g.x, p.y - g.y) < 0.15) _goal.value = null
            }
        }
        // 실행기 목표 진행 (/ts/nav/goal/status): 바뀔 때만 알림, 끝나면 목표 표시를 지움
        bridge.subscribe(Topics.NAV_GOAL_STATUS, Topics.STRING) { m ->
            val o = try { JSONObject(m.optString("data")) } catch (e: Exception) { return@subscribe }
            val st = o.optString("state"); val why = if (o.isNull("why")) "" else o.optString("why")
            val text = when (st) {
                "going" -> "목표로 가는 중"; "done" -> "목표에 도착했어요"; "failed" -> "목표에 못 갔어요"
                "canceled" -> "목표를 취소했어요"; "busy" -> "다른 일을 하는 중이라 지금은 못 가요"; else -> st
            } + if (why.isNotEmpty() && st != "going" && st != "done") " ($why)" else ""
            // 실행기는 일하는 동안 1 Hz, 끝난 뒤 10 s 같은 상태를 반복 → 바뀔 때만 알림
            if (text != lastNav) { lastNav = text; _notice.value = "${now()} $text" }
            if (st == "done" || st == "failed" || st == "canceled" || st == "busy") _goal.value = null
        }
        // RViz 와 같은 그림: 표시용 도형(실행기 2 Hz)·이동 경로. 둘 다 0.5 초에 한 번만 받는다
        bridge.subscribe(Topics.MARKERS, Topics.MARKER_ARRAY, throttleMs = 500) { m -> _marks.value = hold("run", RosMsg.markers(m)) }
        bridge.subscribe(Topics.ARM_OBJECTS, Topics.STRING, throttleMs = 500) { m ->
            ArmObjects.parse(m.optString("data"))?.let { if (it.photo !in cleared) _objects.value = it }   // 지운 사진의 목록은 다시 안 보임
        }
        bridge.subscribe(Topics.SCAN_PHOTO, Topics.COMPRESSED, throttleMs = 1000) { m ->
            Photo.bytes(m)?.let { if (it.first !in cleared) _photo.value = it }   // latched 라 다시 붙으면 같은 사진이 또 옴 → 지운 것은 무시
        }
        bridge.subscribe(Topics.FETCH_STATUS, Topics.STRING) { m ->
            val st = FetchStatus.parse(m.optString("data")) ?: return@subscribe
            // 내 요청 상태만 (다시 붙은 뒤 myReq 가 비어 있으면 일하는 중인 것은 보여 줌)
            // 실행기 상태에는 cmd 가 없을 수 있음 → 내가 보낸 요청의 cmd 를 씀 (scan 거절이 '배달'로 보이지 않게)
            if (st.req == myReq) _fetch.value = st.copy(cmd = myCmd.ifEmpty { st.cmd })
            else if (myReq.isEmpty() && st.busy) _fetch.value = st
        }
        bridge.subscribe(Topics.FURNITURE_MARKERS, Topics.MARKER_ARRAY, throttleMs = 500) { m -> _locMarks.value = hold("loc", RosMsg.markers(m)) }
        bridge.subscribe(Topics.ARM_MARKERS, Topics.MARKER_ARRAY, throttleMs = 500) { m ->
            val mk = RosMsg.markers(m); lastArmRaw = mk
            // 손목 노드는 식기 목록을 10 분 동안 계속 보냄 → 지운 때와 같은 도형이면 안 그림 (새 scan 으로 바뀌면 다시 보임)
            if (clearedArmSig != null && mk.toString().hashCode() == clearedArmSig) _armMarks.value = emptyList()
            else { clearedArmSig = null; _armMarks.value = hold("arm", mk) }
        }
        bridge.subscribe(Topics.MAP_TO_ODOM, Topics.POSE_STAMPED, throttleMs = 200) { m ->
            RosMsg.poseStamped(m)?.let { _mapToOdom.value = Frame2(it.x, it.y, it.yaw) }
        }
        bridge.subscribe(Topics.PLAN, Topics.PATH, throttleMs = 500) { m -> _plan.value = RosMsg.frameId(m) to RosMsg.path(m) }
        if (host.isNotBlank()) bridge.connect(host, port)
    }

    fun saveAndConnect(h: String, p: Int) {
        host = h.trim(); port = p
        bridge.connect(host, port)
    }

    /** 기록 지우기 (리드 11/26): 지난 말·알림·지도 도형·경로·목표·식기함 사진과 목록. 연결 설정과 지금 자세는 그대로 (곧 다시 옴) */
    private val cleared = java.util.Collections.synchronizedSet(HashSet<String>())   // 지운 사진 이름들
    @Volatile private var clearedArmSig: Int? = null
    @Volatile private var lastArmRaw: List<Mark> = emptyList()

    fun clearHistory() {
        _photo.value?.first?.let { cleared.add(it) }
        _objects.value.photo.takeIf { it.isNotEmpty() }?.let { cleared.add(it) }
        clearedArmSig = lastArmRaw.toString().hashCode()
        _say.value = emptyList(); _notice.value = null
        synchronized(held) { held.clear() }
        _marks.value = emptyList(); _locMarks.value = emptyList(); _armMarks.value = emptyList()
        _plan.value = _plan.value.first to emptyList(); _goal.value = null
        _photo.value = null; _objects.value = ArmObjects(); _fetch.value = null
        _status.value = null; _statusAt.value = 0L; btProgress.reset()
        _notice.value = "${now()} 기록을 지웠어요"
    }

    fun sendOrder(table: Int, people: Int, items: Set<String>) {
        val text = Topics.orderText(table, people, items)
        val ok = bridge.publish(Topics.ORDER, JSONObject().put("data", text))
        _notice.value = if (ok) "${now()} 주문 보냄: $text" else "주문 못 보냄: LIMO 와 연결이 끊겨 있습니다"
    }

    /**
     * 도형 묶음(ns)마다 마지막으로 본 것을 3 초 동안 붙잡아 둠. 실행기·위치 추정 노드가 가끔 가구 없는 묶음(또는 빈 DELETEALL)을
     * 한 번씩 보내면 식탁·식기함이 깜빡 사라지던 것을 막는다 (11/23 실물에서 확인). 3 초 넘게 안 오면 지운다.
     */
    private val held = HashMap<String, HashMap<String, Pair<List<Mark>, Long>>>()
    private fun hold(key: String, now: List<Mark>): List<Mark> = synchronized(held) {
        val t = System.currentTimeMillis()
        val m = held.getOrPut(key) { HashMap() }
        now.groupBy { it.ns }.forEach { (ns, items) -> m[ns] = items to t }
        m.entries.removeIf { t - it.value.second > 3000 }
        m.values.flatMap { it.first }
    }

    private fun newReq() = "app-" + java.util.UUID.randomUUID().toString().take(8)

    /** 새로 찍기: 실행기가 팔에 넘겨 식기함을 한 장 찍음 (약 15 s). 목록·사진이 새로 바뀜 */
    fun requestScan() = sendFetch(FetchStatus.scanReq(newReq()), "새로 찍기", "scan", "", null)

    /** 배달: 그 물체를 집어 그 테이블에 놓음 (실행기: 팔 get → 주행 → 놓기) */
    fun requestFetch(obj: ArmObject, table: Int) =
        sendFetch(FetchStatus.fetchReq(newReq(), obj.id, table), "${obj.name}(${obj.id}) → ${table}번 테이블", "fetch", obj.id, table)

    private fun sendFetch(o: JSONObject, what: String, cmd: String, obj: String, table: Int?) {
        val req = o.getString("req")
        val ok = bridge.publish(Topics.FETCH, JSONObject().put("data", o.toString()))
        if (ok) { myReq = req; myCmd = cmd; _fetch.value = FetchStatus(req, cmd, "sent", "", "", obj, table) }
        _notice.value = if (ok) "${now()} 보냄: $what" else "못 보냄: LIMO 와 연결이 끊겨 있습니다"
    }

    /**
     * 지도에서 고른 목표(앱 지도 = home 기준)를 odom 으로 바꿔 자체 실행기 /ts/nav/goal 로 보냄 (리드 11/23: Nav2 안 씀).
     * 실행기 'map' 틀은 localizer map 과 다를 수 있어 odom 으로 보낸다 (메인 세션 안내).
     */
    fun sendGoal(display: Pose2) {
        val p = _frame.value.inverse().apply(display)
        lastNav = ""
        val ok = bridge.publish(Topics.NAV_GOAL, RosMsg.goalMsg(p, "odom"))
        if (ok) _goal.value = p
        _notice.value = if (ok) "${now()} 목표 보냄: odom (%.2f, %.2f) m, %.0f°".format(p.x, p.y, Math.toDegrees(p.yaw))
        else "목표 못 보냄: LIMO 와 연결이 끊겨 있습니다"
    }

    /**
     * 원 터치 복귀 (드론의 '홈으로'): BT 에 /ts/order "home" 을 보내 BT 가 GoTo[home] 으로 출발 자리에 간다.
     * (/ts/nav/goal 은 버린 실행기 입구라 받는 노드가 없음, 11/26 메인 세션. BT 하나만 지휘해 주문과 겹치지 않게)
     */
    fun returnHome() {
        val ok = bridge.publish(Topics.ORDER, JSONObject().put("data", Topics.HOME_ORDER))
        _notice.value = if (ok) "${now()} 출발 자리로 복귀 보냄" else "복귀 못 보냄: LIMO 와 연결이 끊겨 있습니다"
    }

    /** 가구 다시 찾기: LIMO 가 지금 자리에서 보이는 식기함·식탁으로 새 자리를 제안 (돌지 않음). 저장은 confirmFurniture */
    fun relearnFurniture() {
        val ok = bridge.publish(Topics.FURN_RELEARN, JSONObject().put("data", "app"))
        _notice.value = if (ok) "${now()} 가구 다시 찾기 보냄 (지금 자리에서 보기)" else "못 보냄: LIMO 와 연결이 끊겨 있습니다"
    }

    fun confirmFurniture(accept: Boolean) {
        val id = _furn.value?.proposalId ?: ""
        val ok = bridge.publish(Topics.FURN_CONFIRM, JSONObject().put("data", JSONObject().put("accept", accept).put("proposal_id", id).toString()))
        _notice.value = if (!ok) "못 보냄: LIMO 와 연결이 끊겨 있습니다" else if (accept) "${now()} 가구 자리 저장 보냄" else "${now()} 가구 제안 취소 보냄"
    }

    /** 위치 맞추기: LIMO 가 지금 지도의 이 자리·방향에 있다고 /initialpose 로 알림 */
    fun sendInitialPose(display: Pose2) {
        val p = RosMsg.displayToMap(display, _frame.value, _mapToOdom.value)
        val ok = bridge.publish(Topics.INITIAL_POSE, RosMsg.initialPoseMsg(p))
        _notice.value = if (ok) "${now()} 위치 맞추기 보냄: (%.2f, %.2f) m, %.0f°".format(p.x, p.y, Math.toDegrees(p.yaw))
        else "위치 못 보냄: LIMO 와 연결이 끊겨 있습니다"
    }

    /** 목표 취소: 실행기는 /ts/demo/stop 으로 목표를 멈춘다 */
    fun cancelGoal() {
        val ok = bridge.publish(Topics.STOP, JSONObject())
        if (ok) _goal.value = null
        _notice.value = if (ok) "${now()} 목표 취소 보냄 (정지)" else "취소 못 보냄: LIMO 와 연결이 끊겨 있습니다 — LIMO 본체 정지 버튼"
    }

    /**
     * 비상 정지: 0.1 초 간격으로 3 번 보낸다 (한 번이 와이파이에서 빠져도 멈추게).
     * 끊겨 있으면 바로 다시 붙어 보고 2 초 안에 붙으면 그때 보낸다. 그래도 안 되면 화면에 크게 알린다 — LIMO 본체 버튼으로.
     */
    /** 사람이 LIMO 가 든 물건을 손으로 받음 → BT 잠금·팔 다리 '쥐고 있음' 기억을 지움 (/ts/human_ok) */
    fun humanOk() {
        val ok = bridge.publish(Topics.HUMAN_OK, JSONObject().put("data", "app"))
        if (ok) _status.value = _status.value?.copy(held = false)
        _notice.value = if (ok) "${now()} 손으로 받음 보냄 (팔 기억 지움)" else "못 보냄: LIMO 와 연결이 끊겨 있습니다"
    }

    fun emergencyStop() {
        viewModelScope.launch(Dispatchers.IO) {
            if (bridge.conn.value != RosBridge.Conn.CONNECTED) {
                _notice.value = "연결 끊김 — 다시 붙어서 정지를 보내는 중…"
                bridge.reconnectNow()
                val end = System.currentTimeMillis() + 2000
                while (bridge.conn.value != RosBridge.Conn.CONNECTED && System.currentTimeMillis() < end) delay(50)
                if (bridge.conn.value == RosBridge.Conn.CONNECTED) delay(300)   // advertise 가 ROS 쪽에 퍼질 시간
            }
            var sent = 0
            repeat(3) {
                if (bridge.publish(Topics.STOP, JSONObject())) sent++
                delay(100)
            }
            _notice.value = if (sent > 0) "${now()} 비상 정지 보냄 (${sent}번)"
            else "비상 정지 못 보냄! 연결 끊김 — LIMO 를 직접 멈추세요"
        }
    }

    /**
     * 식탁 번호 지정 → /ts/demo/assign (std_msgs/String JSON). 세 가지 (리드 결정 11/19):
     *  - 하나씩: {"table1":"tA"}       식탁 하나 눌러 번호 고르면 그 하나만 보냄
     *  - 한꺼번에: {"table1":"tA","table2":"tB"}
     *  - 자동: {"auto": true}          실행기가 LIMO 에서 가까운 식탁부터 1번, 2번
     * 겹치는 번호 정리·최종 번호는 실행기가 정하고 /ts/demo/scene 의 number·number_by 로 알려 준다 (앱은 그것을 그린다).
     */
    fun assignOne(id: String, number: Int) = sendAssign(JSONObject().put("table$number", id), "${number}번 = $id")

    fun assignAll(map: Map<Int, String>) {
        val o = JSONObject(); map.forEach { (n, id) -> o.put("table$n", id) }
        sendAssign(o, map.entries.sortedBy { it.key }.joinToString(", ") { "${it.key}번 = ${it.value}" })
    }

    fun assignAuto() = sendAssign(JSONObject().put("auto", true), "자동 (가까운 식탁부터)")

    private fun sendAssign(o: JSONObject, what: String) {
        val ok = bridge.publish(Topics.ASSIGN, JSONObject().put("data", o.toString()))
        _notice.value = if (ok) "${now()} 식탁 번호 보냄: $what" else "번호 못 보냄: LIMO 와 연결이 끊겨 있습니다"
    }

    override fun onCleared() {
        bridge.disconnect()
    }

    private fun now() = SimpleDateFormat("HH:mm:ss", Locale.KOREA).format(Date())
}
