package kr.innomvation.limoremote

import org.json.JSONObject

/**
 * '물체 골라 배달' 약속 (메인·팔 세션과 11/19 밤 확정). 앱은 9093 에만 붙는다 (9092 팔 rosbridge 는 안 씀).
 *  - 받기 /ts/arm/objects (String JSON, 2 Hz): 팔이 식기함 사진에서 본 물체들
 *  - 받기 /ts/arm/scan_photo (CompressedImage jpeg, latched): 마지막 전체 사진. header.frame_id = 사진 이름 (objects 의 photo)
 *  - 보내기 /ts/fetch (String JSON): {"req","cmd":"scan"} 새로 찍기 · {"req","cmd":"fetch","object","table","seat"?} 배달
 *  - 받기 /ts/fetch/status (String JSON): {"req","state","stage","reason","object","table"}. 일하는 동안 1 Hz, 끝난 뒤 10 s 더
 */
data class ArmObject(
    val id: String, val kind: String, val name: String, val conf: Double,
    val state: String, val where: String, val photo: String,
    val box: List<Int>?,              // 사진 위 상자 [x1, y1, x2, y2] (px)
    val reachOk: Boolean?,            // null = 모름
    val alongX: Double?,              // 안 닿을 때 옆면 따라 옮겨야 하는 거리 (m)
) {
    /** 앱 목록에 보일 것: 식기함에 놓여 있고 본 것 */
    val pickable get() = state == "seen" && where == "holder"
}

data class ArmObjects(val photo: String = "", val objects: List<ArmObject> = emptyList()) {
    companion object {
        fun parse(text: String): ArmObjects? = try {
            val o = JSONObject(text)
            val arr = o.optJSONArray("objects")
            ArmObjects(o.optString("photo"), (0 until (arr?.length() ?: 0)).mapNotNull { i ->
                val a = arr!!.optJSONObject(i) ?: return@mapNotNull null
                val id = a.optString("id").ifEmpty { return@mapNotNull null }
                val bx = a.optJSONArray("box_px")?.let { b -> if (b.length() == 4) (0 until 4).map { b.optInt(it) } else null }
                val r = a.optJSONObject("reach")
                ArmObject(id, a.optString("kind").ifEmpty { id.substringBefore('#') }, a.optString("name").ifEmpty { id },
                    a.optDouble("conf", 0.0), a.optString("state", "seen"), a.optString("where", "holder"),
                    a.optString("photo").ifEmpty { o.optString("photo") }, bx,
                    if (r != null && r.has("ok")) r.optBoolean("ok") else null,
                    if (r != null && r.has("along_x_m") && !r.isNull("along_x_m")) r.optDouble("along_x_m") else null)
            })
        } catch (e: Exception) { null }
    }
}

data class FetchStatus(val req: String, val cmd: String, val state: String, val stage: String, val reason: String,
                       val obj: String, val table: Int?, val next: String = "") {
    val busy get() = state == "accepted" || state == "running"
    val finished get() = state == "done" || state == "failed" || state == "rejected"

    /** 화면 한 줄 */
    fun text(name: (String) -> String): String {
        val what = if (cmd == "scan") "사진 찍기" else "${name(obj)} → ${table ?: "?"}번 테이블"
        val st = when (state) {
            "accepted" -> "받음"; "running" -> STAGE[stage] ?: stage.ifEmpty { "하는 중" }
            "done" -> "끝"; "failed" -> "실패"; "rejected" -> "못 함"; else -> state
        }
        // 거절 이유는 실행기가 한국어 문장으로, 실패 이유는 코드로 보냄 (실행기 NEXT_OF 기준)
        val why = if (state == "failed") REASON[reason] ?: reason else reason
        val nx = NEXT[next]?.let { " → $it" } ?: ""
        return "$what · $st" + if (why.isNotEmpty() && (state == "failed" || state == "rejected")) " ($why)$nx" else ""
    }

    companion object {
        val STAGE = mapOf("scan" to "찍는 중", "to_holder" to "식기함으로 가는 중", "pick" to "집는 중",
            "to_table" to "테이블로 가는 중", "place" to "놓는 중")

        val REASON = mapOf(
            "no_object" to "식기함에서 그 물체를 못 찾음", "unreachable" to "팔이 닿지 않음",
            "unreachable_here" to "이 자리에서는 팔이 닿지 않음", "still_unreachable" to "옮겨 섰는데도 닿지 않음",
            "restop_too_far" to "옮겨 설 거리가 너무 멂", "need_move" to "리모를 옮겨야 함", "pick_fail" to "집기 실패",
            "scan_fail" to "식기함 찍기 실패", "park_fail" to "주차 실패", "restop_fail" to "옮겨 서기 실패",
            "closer_fail" to "식기함에 더 붙기 실패", "holder_not_found" to "식기함을 찾지 못함")
        val NEXT = mapOf("other" to "다른 물체로", "defer" to "나중에 다시", "give_up" to "포기")

        fun parse(text: String): FetchStatus? = try {
            val o = JSONObject(text)
            FetchStatus(o.optString("req"), o.optString("cmd").ifEmpty { if (o.optString("stage") == "scan") "scan" else "fetch" },
                o.optString("state"), o.optString("stage"), o.optString("reason"), o.optString("object"),
                if (o.has("table") && !o.isNull("table")) o.optInt("table") else null, if (o.isNull("next")) "" else o.optString("next"))
        } catch (e: Exception) { null }

        fun scanReq(req: String): JSONObject = JSONObject().put("req", req).put("cmd", "scan")
        fun fetchReq(req: String, obj: String, table: Int): JSONObject =
            JSONObject().put("req", req).put("cmd", "fetch").put("object", obj).put("table", table)
    }
}

object Photo {
    /** sensor_msgs/CompressedImage (rosbridge JSON: data 는 base64 문자열) → (사진 이름, jpeg 바이트) */
    fun bytes(msg: JSONObject): Pair<String, ByteArray>? = try {
        val name = msg.optJSONObject("header")?.optString("frame_id") ?: ""
        val d = msg.opt("data")
        val b = when (d) {
            is String -> java.util.Base64.getDecoder().decode(d)
            is org.json.JSONArray -> ByteArray(d.length()) { d.optInt(it).toByte() }
            else -> null
        }
        b?.let { name to it }
    } catch (e: Exception) { null }
}
