package kr.innomvation.limoremote

/**
 * BT (py_bt_ros, 11/26 부터 LIMO 의 주문 실행) 가 /ts/status 로 내는 진행 문장을 앱의 진행 카드 (DemoStatus) 로 바꾼다.
 *
 * 12/11: 앱은 11/26 에 없앤 자체 실행기의 /ts/demo/status (JSON) 를 보고 있어서, BT 로 바뀐 뒤에는 진행 상황이 안 떴다.
 * BT 는 JSON 이 아니라 사람이 읽는 한 줄 문장을 낸다 (bt_nodes.py say()). 그래서 문장 앞부분으로 상태를 쌓는다.
 * 알아듣는 문장 (bt_nodes.py, sync/limo-1211):
 *   주문: 테이블 1, 2자리 → 작업 8개 (plate, cup, …)      → 새 주문, 진행 중
 *   주문 거절: …                                          → 거절 (state 는 그대로)
 *   작업 시작: cup → table1_seat1 (남은 작업 3개)          → 물건, 식기함으로 이동
 *   이동: holder_s1 … / 이동: table1_seat1 … / 이동: home → 단계 (식기함·식탁·복귀)
 *   주차 완료: holder_s1 / 주차 완료: table1_seat1        → 집기 / 놓기
 *   작업 성공·실패·미룸·포기: cup → table1_seat1 …        → 끝난·실패 물건
 *   정지 요청 …                                           → 정지됨
 *   MISSION_DONE …                                        → 완료 (실패·중단이 있으면 실패)
 * 그 밖의 문장은 message 로만 보여 준다. 형식이 바뀌면 이 파일과 bt_nodes.py 를 같이 고친다.
 */
class BtProgress {
    private var cur = DemoStatus()
    private var total = 0
    private val done = mutableListOf<String>()
    private val failed = mutableListOf<String>()

    /** 문장 하나를 받아 지금 상태를 돌려준다. */
    fun feed(line: String): DemoStatus {
        val t = line.trim()
        var s = cur.copy(message = t, heartbeat = false)
        when {
            t.startsWith("주문 거절") -> s = s.copy(rejected = t.substringAfter(":").trim())
            t.startsWith("사람 확인 받음") -> s = s.copy(held = false)
            t.startsWith("주문:") -> {
                total = Regex("작업 (\\d+)개").find(t)?.groupValues?.get(1)?.toInt() ?: 0
                done.clear(); failed.clear()
                s = DemoStatus(state = "running", message = t, heartbeat = false, held = cur.held)
            }
            t.startsWith("작업 시작:") -> s = s.copy(state = "running", item = itemOf(t), step = "holder", result = "")
            t.startsWith("이동: home") -> s = s.copy(step = "home")
            t.startsWith("이동: holder") -> s = s.copy(step = "holder")
            t.startsWith("이동: table") -> s = s.copy(step = "table")
            t.startsWith("주차 완료: holder") -> s = s.copy(step = "pick")
            t.startsWith("주차 완료: table") -> s = s.copy(step = "place")
            t.startsWith("찾음:") || t.startsWith("집음:") -> s = s.copy(step = "pick")
            t.startsWith("작업 성공:") -> { done += itemOf(t); s = s.copy(result = "ok") }
            t.startsWith("작업 포기:") -> { failed += itemOf(t); s = s.copy(result = "failed") }
            t.startsWith("작업 실패:") -> s = s.copy(result = "retry")
            t.startsWith("정지 요청") -> s = s.copy(state = "stopped", error = "앱·버튼 정지 요청")
            t.startsWith("MISSION_DONE") -> {
                val bad = Regex("실패 (\\d+)개").find(t)?.groupValues?.get(1)?.toInt() ?: 0
                val abort = t.substringAfter("중단: ", "").substringBefore(" | ")
                s = s.copy(
                    state = if (cur.state == "stopped") "stopped" else if (bad > 0 || abort.isNotEmpty()) "failed" else "done",
                    step = "home", error = abort,
                )
            }
        }
        if (t.contains("든 채")) s = s.copy(held = true)      // '작업 포기: cup 을 든 채라 …', MISSION_DONE '… 든 채 놓지 못함'
        val left = (total - done.size - failed.size).coerceAtLeast(0)
        s = s.copy(done = done.toList(), failed = failed.toList(), left = List(left) { "" })
        cur = s
        return s
    }

    fun reset() { cur = DemoStatus(); total = 0; done.clear(); failed.clear() }

    private fun itemOf(t: String) = t.substringAfter(":").trim().substringBefore(" ").substringBefore("→").trim()
}
