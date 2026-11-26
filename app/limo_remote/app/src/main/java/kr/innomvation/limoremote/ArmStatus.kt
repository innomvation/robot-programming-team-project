package kr.innomvation.limoremote

import org.json.JSONObject

/** 위쪽 상태 줄에 쓰는 팔·단계 요약 (/ts/arm/status JSON 에서). 드론 앱 상단 줄처럼 늘 보이게. */
data class ArmStatus(val alive: Boolean, val busy: Boolean, val locked: Boolean, val alarm: Boolean,
                     val phase: String, val lean: Boolean, val grip: Double?, val tempMaxC: Int? = null) {
    /** 단계 한국어: drive → 주행, arm → 팔 작업, idle → 대기 */
    val phaseKo: String get() = when (phase) { "drive" -> "주행"; "arm" -> "팔 작업"; "idle", "" -> "대기"; else -> phase }
    val armKo: String get() = when {
        !alive -> "꺼짐"; alarm -> "경보"; busy -> "움직이는 중"; locked -> "잠김"; else -> "정상"
    }
    companion object {
        fun parse(text: String): ArmStatus? = try {
            val j = JSONObject(text)
            val a = j.optJSONObject("alarm")
            val alarm = a?.optString("state")?.let { it.isNotEmpty() && it != "ok" } ?: false   // "ok" | warn | stop
            val temp = a?.let { if (it.has("temp_max_c") && !it.isNull("temp_max_c")) it.optInt("temp_max_c") else null }
            ArmStatus(j.optBoolean("alive", false), j.optBoolean("busy", false), j.optBoolean("locked", false), alarm,
                j.optString("phase"), j.optBoolean("lean", false), if (j.isNull("g")) null else j.optDouble("g"), temp)
        } catch (e: Exception) { null }
    }
}
