package kr.innomvation.limoremote

import org.json.JSONArray
import org.json.JSONObject
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.sin

/** LIMO 자세 (출발 자리 home 기준, m·rad). */
data class Pose2(val x: Double, val y: Double, val yaw: Double)

/** 지도에 그릴 물체 (가운데 x,y, 방향 yaw, 크기 w×h). kind: holder | table | other. confirmed=false 면 점선 (아직 가까이서 안 맞춤) */
data class SceneObject(val kind: String, val name: String, val x: Double, val y: Double, val yaw: Double, val w: Double, val h: Double,
                       val confirmed: Boolean = true, val id: String = "", val number: Int? = null,
                       val numberBy: String = "",     // 번호를 누가 붙였나: app | auto | default | ""
                       val merged: Boolean = false,   // 식탁 두 개를 붙여 하나로 본 것 (번호는 작은 번호, 큰 번호는 없어짐)
                       val seats: Int? = null) {      // 실행기가 주면 그대로 들고만 있음 (앱 인원 선택은 1·2 고정)
    /** 지도에 번호 옆 작게: 맵(미리 저장한 맵의 번호, 기본)/앱/자동 */
    val numberByKo: String get() = when (numberBy) { "map" -> "맵"; "app", "manual" -> "앱"; "auto" -> "자동"; "default" -> "기본"; else -> numberBy }

    /** 화면 이름: 식탁은 번호가 있으면 "1번 식탁", 없으면 "식탁 ?" */
    val label: String get() = when {
        kind == "table" && number != null -> "${number}번 식탁"
        kind == "table" -> "식탁 ?"
        else -> name.ifEmpty { kind }
    }

    /** 세계 좌표 (x, y) 가 이 물체 안(여유 margin m)인지 */
    fun contains(px: Double, py: Double, margin: Double = 0.15): Boolean {
        val c = cos(-yaw); val s = sin(-yaw)
        val dx = px - x; val dy = py - y
        val lx = c * dx - s * dy; val ly = s * dx + c * dy
        return kotlin.math.abs(lx) <= w / 2 + margin && kotlin.math.abs(ly) <= h / 2 + margin
    }
}

/**
 * /ts/demo/scene (std_msgs/String JSON). 형식은 실행기(feature/limo-demo-runner) docs/setup/limo_demo_runner.md
 * "리모컨 앱과 붙기" 가 기준. 좌표는 출발 자리(home) 기준 (x 앞, y 왼쪽, m, yaw rad).
 * {"frame":"home", "robot":{"x","y","yaw"},
 *  "furniture":[{"id":"holder"|"tA"|"tB"…,"kind","x","y","yaw","w","h","confirmed","number":1|2|null}],
 *  식탁 배치가 무작위라 식탁 id(tA·tB)는 번호와 상관없다. number 가 null 이면 아직 번호 없음 → 앱에서 눌러 /ts/demo/assign 으로 정함.
 *  식탁 두 개를 붙이면 큰 식탁 하나로 온다: "merged":true, number 는 작은 번호 (형식은 실행기에서 확정 예정). 인원은 그대로 1·2.
 *  옛 형식 id "table1"·"table2" 는 number 가 없으면 id 의 숫자를 번호로 본다.
 *  "goal":{"name","x","y","yaw"} 또는 null, "path":[[x,y],…], "seq", "t"}
 * robot 은 home 기준 LIMO 자세 → 앱은 이것과 /odometry/filtered(odom 기준)를 비교해 두 좌표를 맞춘다.
 */
data class Scene(val objects: List<SceneObject> = emptyList(), val goal: Pose2? = null, val path: List<Pair<Double, Double>> = emptyList(),
                 val robot: Pose2? = null) {
    companion object {
        private val NAME = mapOf("holder" to "식기함")

        /** JSON null 을 "null" 글자로 바꾸지 않는 optString (org.json 은 null 이면 "null" 을 돌려줌) */
        private fun str(o: JSONObject, k: String) = if (o.isNull(k)) "" else o.optString(k)

        fun parse(text: String): Scene? = try {
            val o = JSONObject(text)
            val objs = o.optJSONArray("furniture") ?: o.optJSONArray("objects") ?: JSONArray()
            Scene(
                objects = (0 until objs.length()).map { i ->
                    val a = objs.getJSONObject(i)
                    val id = a.optString("id")
                    val kind = a.optString("kind").ifEmpty { if (id.startsWith("table")) "table" else id }
                    val number = if (a.has("number") && !a.isNull("number")) a.optInt("number")
                        else Regex("^table(\\d)$").find(id)?.groupValues?.get(1)?.toInt()
                    SceneObject(kind, a.optString("name").ifEmpty { NAME[id] ?: id }, a.optDouble("x"), a.optDouble("y"),
                        a.optDouble("yaw", 0.0), a.optDouble("w", 0.3), a.optDouble("h", 0.3), a.optBoolean("confirmed", true),
                        id = id, number = number, numberBy = str(a, "number_by").ifEmpty { str(a, "assigned_by") },
                        merged = a.optBoolean("merged", false), seats = if (a.has("seats") && !a.isNull("seats")) a.optInt("seats") else null)
                },
                robot = o.optJSONObject("robot")?.let { Pose2(it.optDouble("x"), it.optDouble("y"), it.optDouble("yaw", 0.0)) },
                goal = o.optJSONObject("goal")?.let { Pose2(it.optDouble("x"), it.optDouble("y"), it.optDouble("yaw", 0.0)) },
                path = o.optJSONArray("path")?.let { p ->
                    (0 until p.length()).map { i -> p.getJSONArray(i).let { it.getDouble(0) to it.getDouble(1) } }
                } ?: emptyList(),
            )
        } catch (e: Exception) { null }
    }
}

/** odom 좌표 → home 좌표 바꾸기 (회전 dyaw 뒤 이동 dx,dy). scene.robot 과 같은 때의 odom 자세로 구한다. */
data class Frame2(val dx: Double = 0.0, val dy: Double = 0.0, val dyaw: Double = 0.0) {
    fun apply(p: Pose2): Pose2 {
        val c = cos(dyaw); val s = sin(dyaw)
        return Pose2(dx + c * p.x - s * p.y, dy + s * p.x + c * p.y, p.yaw + dyaw)
    }

    /** 거꾸로 (A 기준 B 의 자세 → B 기준 A 의 자세) */
    fun inverse(): Frame2 {
        val c = cos(dyaw); val s = sin(dyaw)
        return Frame2(-(c * dx + s * dy), -(-s * dx + c * dy), -dyaw)
    }

    companion object {
        /** home 기준 자세 h 와 odom 기준 자세 o 가 같은 순간의 LIMO 일 때 */
        fun between(o: Pose2, h: Pose2): Frame2 {
            val dyaw = h.yaw - o.yaw
            val c = cos(dyaw); val s = sin(dyaw)
            return Frame2(h.x - (c * o.x - s * o.y), h.y - (s * o.x + c * o.y), dyaw)
        }
    }
}

/** RViz 표시용 도형 하나 (평면으로 본 것). type: cube·cylinder·sphere·arrow·text. 색은 0~1. */
data class Mark(val ns: String, val type: String, val x: Double, val y: Double, val yaw: Double,
                val sx: Double, val sy: Double, val r: Float, val g: Float, val b: Float, val a: Float, val text: String = "",
                val frame: String = "odom") {
    fun moved(f: Frame2): Mark { val p = f.apply(Pose2(x, y, yaw)); return copy(x = p.x, y = p.y, yaw = p.yaw) }
}

object RosMsg {
    private fun yawOf(q: JSONObject?): Double {
        if (q == null) return 0.0
        val (qx, qy, qz, qw) = listOf("x", "y", "z", "w").map { q.optDouble(it, 0.0) }
        return atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
    }

    /**
     * visualization_msgs/MarkerArray → 평면 도형. 실행기는 매번 DELETEALL + 전체를 보내므로 받은 것으로 통째로 바꾼다.
     * 지우기(DELETE·DELETEALL)와 모르는 모양은 뺀다.
     */
    fun markers(ma: JSONObject): List<Mark> {
        val arr = ma.optJSONArray("markers") ?: return emptyList()
        val types = mapOf(0 to "arrow", 1 to "cube", 2 to "sphere", 3 to "cylinder", 9 to "text")
        val out = ArrayList<Mark>()
        for (i in 0 until arr.length()) {
            val m = arr.optJSONObject(i) ?: continue
            if (m.optInt("action", 0) != 0) continue
            val type = types[m.optInt("type", -1)] ?: continue
            val pose = m.optJSONObject("pose") ?: continue
            val pos = pose.optJSONObject("position") ?: continue
            val sc = m.optJSONObject("scale"); val c = m.optJSONObject("color")
            out += Mark(m.optString("ns"), type, pos.optDouble("x"), pos.optDouble("y"), yawOf(pose.optJSONObject("orientation")),
                sc?.optDouble("x", 0.05) ?: 0.05, sc?.optDouble("y", 0.05) ?: 0.05,
                (c?.optDouble("r", 1.0) ?: 1.0).toFloat(), (c?.optDouble("g", 1.0) ?: 1.0).toFloat(),
                (c?.optDouble("b", 1.0) ?: 1.0).toFloat(), (c?.optDouble("a", 1.0) ?: 1.0).toFloat(), m.optString("text"),
                frame = m.optJSONObject("header")?.optString("frame_id")?.trimStart('/')?.ifEmpty { null } ?: "odom")
        }
        return out
    }

    /** 메시지의 header.frame_id (앞 '/' 뗌, 없으면 odom) */
    fun frameId(msg: JSONObject): String = msg.optJSONObject("header")?.optString("frame_id")?.trimStart('/')?.ifEmpty { null } ?: "odom"

    /**
     * 틀 이름 → odom 으로 바꾸는 변환. odom 그대로, map 은 TF map→odom 의 거꾸로 (/ts/localizer/map_to_odom 이 오면, 안 오면 map = odom),
     * 그 밖(base_link·팔 링크 등 몸 기준)은 지금 LIMO 자세로 근사. 모르면 null (안 그림).
     */
    fun toOdom(frame: String, mapToOdom: Frame2?, pose: Pose2?): Frame2? = when (frame) {
        "odom" -> Frame2()
        "map" -> mapToOdom?.inverse() ?: Frame2()
        else -> pose?.let { Frame2(it.x, it.y, it.yaw) }
    }

    /**
     * 앱 지도(home 기준) 자세 → map 자세. home→odom 은 frame(odom→home)의 거꾸로, odom→map 은 TF map→odom
     * (/ts/localizer/map_to_odom = odom 의 map 기준 자세) 그대로. map→odom 을 아직 못 받았으면 map = odom.
     */
    fun displayToMap(p: Pose2, frame: Frame2, mapToOdom: Frame2?): Pose2 {
        val odom = frame.inverse().apply(p)
        return mapToOdom?.apply(odom) ?: odom
    }

    /** map 자세 → 앱 지도(home 기준) 자세 (displayToMap 의 거꾸로) */
    fun mapToDisplay(p: Pose2, frame: Frame2, mapToOdom: Frame2?): Pose2 = frame.apply(mapToOdom?.inverse()?.apply(p) ?: p)

    /** geometry_msgs/Pose JSON (평면) */
    fun poseJson(p: Pose2): JSONObject = JSONObject()
        .put("position", JSONObject().put("x", p.x).put("y", p.y).put("z", 0.0))
        .put("orientation", JSONObject().put("x", 0.0).put("y", 0.0).put("z", sin(p.yaw / 2)).put("w", cos(p.yaw / 2)))

    /** stamp 0 = "가장 최근 TF 로" (RViz 와 같음) */
    fun header(frame: String): JSONObject = JSONObject().put("frame_id", frame).put("stamp", JSONObject().put("sec", 0).put("nanosec", 0))

    /** 목표 메시지 (PoseStamped). 자체 실행기 /ts/nav/goal 은 frame odom (실행기 map 틀과 localizer map 이 다를 수 있음) */
    fun goalMsg(p: Pose2, frame: String = "map"): JSONObject = JSONObject().put("header", header(frame)).put("pose", poseJson(p))

    /** /initialpose 메시지 (PoseWithCovarianceStamped, frame map). 공분산 x·y 0.25, yaw 0.07 (메인 세션 요청) */
    fun initialPoseMsg(p: Pose2): JSONObject {
        val cov = org.json.JSONArray(); repeat(36) { cov.put(0.0) }
        cov.put(0, 0.25); cov.put(7, 0.25); cov.put(35, 0.07)
        return JSONObject().put("header", header("map")).put("pose", JSONObject().put("pose", poseJson(p)).put("covariance", cov))
    }

    /** nav_msgs/Path → 점들 (많으면 300 개 안으로 솎음) */
    fun path(p: JSONObject): List<Pose2> {
        val arr = p.optJSONArray("poses") ?: return emptyList()
        val step = maxOf(1, arr.length() / 300)
        val out = ArrayList<Pose2>()
        var i = 0
        while (i < arr.length()) {
            arr.optJSONObject(i)?.optJSONObject("pose")?.let { ps ->
                ps.optJSONObject("position")?.let { out += Pose2(it.optDouble("x"), it.optDouble("y"), yawOf(ps.optJSONObject("orientation"))) }
            }
            i += step
        }
        if (arr.length() > 0 && (arr.length() - 1) % step != 0)
            arr.optJSONObject(arr.length() - 1)?.optJSONObject("pose")?.optJSONObject("position")?.let { out += Pose2(it.optDouble("x"), it.optDouble("y"), 0.0) }
        return out
    }

    /** geometry_msgs/PoseStamped → 평면 자세 */
    fun poseStamped(ps: JSONObject): Pose2? {
        val p = ps.optJSONObject("pose") ?: return null
        val pos = p.optJSONObject("position") ?: return null
        return Pose2(pos.optDouble("x"), pos.optDouble("y"), yawOf(p.optJSONObject("orientation")))
    }

    /** nav_msgs/Odometry → 평면 자세 */
    fun pose(odom: JSONObject): Pose2? {
        val p = odom.optJSONObject("pose")?.optJSONObject("pose") ?: return null
        val pos = p.optJSONObject("position") ?: return null
        val q = p.optJSONObject("orientation") ?: return null
        val (qx, qy, qz, qw) = listOf("x", "y", "z", "w").map { q.optDouble(it, 0.0) }
        val yaw = atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
        return Pose2(pos.optDouble("x"), pos.optDouble("y"), yaw)
    }

    /** sensor_msgs/LaserScan → LIMO 기준 점들 (x 앞, y 왼쪽). 범위 밖·NaN(rosbridge 는 null 로 보냄)은 뺀다. */
    fun scanPoints(scan: JSONObject, step: Int = 2): List<Pair<Float, Float>> {
        val r = scan.optJSONArray("ranges") ?: return emptyList()
        val a0 = scan.optDouble("angle_min"); val da = scan.optDouble("angle_increment")
        val lo = scan.optDouble("range_min", 0.05); val hi = scan.optDouble("range_max", 12.0)
        val out = ArrayList<Pair<Float, Float>>(r.length() / step + 1)
        var i = 0
        while (i < r.length()) {
            val d = r.optDouble(i, Double.NaN)
            if (!d.isNaN() && d > lo && d < hi) {
                val a = a0 + i * da
                out += (d * cos(a)).toFloat() to (d * sin(a)).toFloat()
            }
            i += step
        }
        return out
    }
}
