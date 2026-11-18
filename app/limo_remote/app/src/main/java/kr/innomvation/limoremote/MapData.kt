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
                       val confirmed: Boolean = true)

/**
 * /ts/demo/scene (std_msgs/String JSON). 형식은 실행기(feature/limo-demo-runner) docs/setup/limo_demo_runner.md
 * "리모컨 앱과 붙기" 가 기준. 좌표는 출발 자리(home) 기준 (x 앞, y 왼쪽, m, yaw rad).
 * {"frame":"home", "robot":{"x","y","yaw"},
 *  "furniture":[{"id":"holder"|"table1"|"table2","kind","x","y","yaw","w","h","confirmed"}],
 *  "goal":{"name","x","y","yaw"} 또는 null, "path":[[x,y],…], "seq", "t"}
 * robot 은 home 기준 LIMO 자세 → 앱은 이것과 /odometry/filtered(odom 기준)를 비교해 두 좌표를 맞춘다.
 */
data class Scene(val objects: List<SceneObject> = emptyList(), val goal: Pose2? = null, val path: List<Pair<Double, Double>> = emptyList(),
                 val robot: Pose2? = null) {
    companion object {
        private val NAME = mapOf("holder" to "식기함", "table1" to "1번 식탁", "table2" to "2번 식탁", "table3" to "3번 식탁")

        fun parse(text: String): Scene? = try {
            val o = JSONObject(text)
            val objs = o.optJSONArray("furniture") ?: o.optJSONArray("objects") ?: JSONArray()
            Scene(
                objects = (0 until objs.length()).map { i ->
                    val a = objs.getJSONObject(i)
                    val id = a.optString("id")
                    val kind = a.optString("kind").ifEmpty { if (id.startsWith("table")) "table" else id }
                    SceneObject(kind, a.optString("name").ifEmpty { NAME[id] ?: id }, a.optDouble("x"), a.optDouble("y"),
                        a.optDouble("yaw", 0.0), a.optDouble("w", 0.3), a.optDouble("h", 0.3), a.optBoolean("confirmed", true))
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
