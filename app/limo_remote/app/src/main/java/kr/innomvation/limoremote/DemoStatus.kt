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
    val result: String = "",
    val message: String = "",
) {
    companion object {
        fun parse(text: String): DemoStatus = try {
            val o = JSONObject(text)
            DemoStatus(
                state = o.optString("state"),
                step = o.optString("step"),
                item = o.optString("item"),
                result = o.optString("result"),
                message = o.optString("message"),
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
    }

    val stateKo get() = ko(STATE_KO, state)
    val stepKo get() = ko(STEP_KO, step)
    val itemKo get() = ko(ITEM_KO, item)
}
