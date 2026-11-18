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
    /** 지도에 번호 옆 작게: 앱/자동 (map = 미리 정해진 지도 번호라 따로 안 적음) */
    val numberByKo: String get() = when (numberBy) { "app", "manual" -> "앱"; "auto" -> "자동"; "default" -> "기본"; "map", "" -> ""; else -> numberBy }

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

    companion object {
        /** home 기준 자세 h 와 odom 기준 자세 o 가 같은 순간의 LIMO 일 때 */
        fun between(o: Pose2, h: Pose2): Frame2 {
            val dyaw = h.yaw - o.yaw
            val c = cos(dyaw); val s = sin(dyaw)
            return Frame2(h.x - (c * o.x - s * o.y), h.y - (s * o.x + c * o.y), dyaw)
        }
    }
}

object RosMsg {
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
