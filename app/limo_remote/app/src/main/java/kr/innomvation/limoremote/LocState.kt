package kr.innomvation.limoremote

import org.json.JSONObject

/** 위치 추정 요약 (/ts/localizer/state). 앱 위쪽 상태 줄에 '위치: 가구로 맞춤 / 안 맞춤 / 길 잃음' 으로 보인다 (리드 11/26). */
data class LocState(val source: String, val seq: Int, val lost: Boolean, val why: String) {
    companion object {
        fun parse(text: String): LocState? = try {
            val j = JSONObject(text)
            LocState(j.optString("source"), j.optInt("seq"), j.optBoolean("lost", false),
                j.optString("lost_why").ifEmpty { j.optString("why") })
        } catch (e: Exception) { null }
    }
}

/** seq 가 마지막으로 바뀐 때(ms)와 지금(ms)으로 한국어 요약과 좋음 여부 */
fun locSummary(s: LocState?, changedAt: Long, now: Long): Pair<String, Boolean?> {
    if (s == null) return "모름" to null
    if (s.lost) return "길 잃음" to false
    val ago = ((now - changedAt) / 1000).coerceAtLeast(0)
    return when (s.source) {
        "furniture" -> (if (ago < 15) "가구로 맞춤" else "가구로 맞춤 ${ago}초 전") to (ago < 30)
        "initialpose" -> "직접 맞춤" to true
        "restore" -> "저장값 (안 맞춤)" to false
        "start" -> "출발 자리 가정" to null
        else -> s.source to null
    }
}
