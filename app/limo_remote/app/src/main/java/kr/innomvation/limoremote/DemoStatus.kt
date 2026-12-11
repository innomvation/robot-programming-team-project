package kr.innomvation.limoremote

import org.json.JSONObject

/**
 * /ts/demo/status 의 내용 (std_msgs/String 안의 JSON).
 * 예: {"state":"running","step":"pick","item":"cup","result":"","message":"컵 집는 중"}
 * state: idle | running | done | failed | stopped. 모르는 칸은 빈칸으로 둔다.
 * JSON 이 아니면 받은 글자를 message 로 그대로 보여 준다 (실행기 쪽 형식이 정해지기 전에도 쓸 수 있게).
 */
data class DemoStatus(
    val state: String = "",
    val step: String = "",
    val item: String = "",
    val result: String = "",        // 물건 하나의 결과 (전체 결과는 state)
    val message: String = "",
    val done: List<String> = emptyList(),     // 실행기 덧붙인 칸: 끝난·실패·남은 물건
    val failed: List<String> = emptyList(),
    val left: List<String> = emptyList(),
    val rejected: String = "",      // 거절한 주문 문장
    val error: String = "",         // 중단 이유
    val seq: Long = -1,             // 보낸 번호 (늘어나야 살아 있음)
    val tableAssign: String = "",   // 식탁 번호: needed(지정 필요) | default(기본 규칙으로 붙임) | manual(앱에서 정함) | ""
    val heartbeat: Boolean = true,
    val held: Boolean = false,      // 12/11: 앞 주문이 물건을 '든 채' 끝남 → 사람이 받고 '손으로 받았어요' (/ts/human_ok) 를 눌러야 다음 주문이 집는다  // 보내는 쪽이 주기적으로 보내나. BT (/ts/status, BtStatus.kt) 는 일이 있을 때만 보내서 false → "상태가 N초째 안 옵니다" 경고를 안 띄움
) {
    /** 진행 비율. 실행기가 done·failed·left 를 주면 그것으로, 아니면 null (화면이 단계로 대신 계산). */
    val fraction: Float?
        get() {
            val total = done.size + failed.size + left.size
            return if (total == 0) null else (done.size + failed.size).toFloat() / total
        }

    companion object {
        fun parse(text: String): DemoStatus = try {
            val o = JSONObject(text)
            DemoStatus(
                state = o.optString("state"),
                step = o.optString("step"),
                item = o.optString("item"),
                result = o.optString("result"),
                message = o.optString("message"),
                done = list(o, "done"), failed = list(o, "failed"), left = list(o, "left"),
                rejected = o.optString("rejected"), error = o.optString("error"),
                seq = o.optLong("seq", -1),
                tableAssign = tableAssign(o),
            )
        } catch (e: Exception) {
            DemoStatus(message = text)
        }

        private val STATE_KO = mapOf("idle" to "대기", "running" to "진행 중", "done" to "완료",
            "failed" to "실패", "stopped" to "정지됨")
        private val STEP_KO = mapOf("holder" to "식기함으로 이동", "pick" to "집기", "table" to "식탁으로 이동",
            "place" to "놓기", "home" to "복귀")
        private val ITEM_KO = mapOf("plate" to "접시", "cup" to "컵", "spoon" to "숟가락", "chopsticks" to "젓가락")

        fun ko(map: Map<String, String>, v: String) = map[v] ?: v

        /**
         * 실행기(60affca)는 table_assign 을 {"needed": 번호 없는 식탁 있음, "default": 자동 규칙으로 붙은 번호 있음} 으로 보낸다.
         * 글자("needed"·"default")로 와도, 칸이 없으면 message 문구로도 알아본다.
         */
        private fun tableAssign(o: JSONObject): String {
            o.optJSONObject("table_assign")?.let { a ->
                return when { a.optBoolean("needed") -> "needed"; a.optBoolean("default") -> "default"; else -> "" }
            }
            if (o.has("table_assign") && !o.isNull("table_assign")) return o.optString("table_assign")
            val m = o.optString("message")
            return when { "번호 지정 필요" in m -> "needed"; "기본 규칙으로 번호" in m -> "default"; else -> "" }
        }

        private fun list(o: JSONObject, k: String): List<String> =
            o.optJSONArray(k)?.let { a -> (0 until a.length()).map { a.optString(it) } } ?: emptyList()
    }

    val stateKo get() = ko(STATE_KO, state)
    val stepKo get() = ko(STEP_KO, step)
    val itemKo get() = ko(ITEM_KO, item)
}
