package kr.innomvation.limoremote

import org.json.JSONArray
import org.json.JSONObject
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.sin

/** LIMO 자세 (출발 자리 home 기준, m·rad). */
data class Pose2(val x: Double, val y: Double, val yaw: Double)

/** 지도에 그릴 물체 (가운데 x,y, 방향 yaw, 크기 w×h). kind: holder | table | other */
data class SceneObject(val kind: String, val name: String, val x: Double, val y: Double, val yaw: Double, val w: Double, val h: Double)

/**
 * /ts/demo/scene (std_msgs/String JSON, 제안). 실행기가 등록한 물체 위치와 지금 가려는 자리를 알려 준다.
 * {"objects":[{"kind":"holder","name":"식기함","x":1.5,"y":1.0,"yaw":0.0,"w":0.6,"h":0.4}, …],
 *  "goal":{"x":1.5,"y":0.6,"yaw":0.0}, "path":[[0,0],[1.5,0.6]]}
 */
data class Scene(val objects: List<SceneObject> = emptyList(), val goal: Pose2? = null, val path: List<Pair<Double, Double>> = emptyList()) {
    companion object {
        fun parse(text: String): Scene? = try {
            val o = JSONObject(text)
            val objs = o.optJSONArray("objects") ?: JSONArray()
            Scene(
                objects = (0 until objs.length()).map { i ->
                    val a = objs.getJSONObject(i)
                    SceneObject(a.optString("kind"), a.optString("name"), a.optDouble("x"), a.optDouble("y"),
                        a.optDouble("yaw", 0.0), a.optDouble("w", 0.3), a.optDouble("h", 0.3))
                },
                goal = o.optJSONObject("goal")?.let { Pose2(it.optDouble("x"), it.optDouble("y"), it.optDouble("yaw", 0.0)) },
                path = o.optJSONArray("path")?.let { p ->
                    (0 until p.length()).map { i -> p.getJSONArray(i).let { it.getDouble(0) to it.getDouble(1) } }
                } ?: emptyList(),
            )
        } catch (e: Exception) { null }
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
