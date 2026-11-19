package kr.innomvation.limoremote

import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.SupervisorJob
import org.json.JSONObject
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Assume.assumeTrue
import org.junit.Test
import java.io.File

/** 목표 보내기·위치 맞추기: 앱 지도(home) ↔ odom ↔ map 변환과 메시지 모양 */
class GoalTest {
    // 가짜 LIMO 와 같은 숫자: odom 원점이 home(=map) 에서 (0.4, -0.25, 0.35)
    private val odomInMap = Frame2(0.4, -0.25, 0.35)

    @Test fun displayToMapRoundTrip() {
        // LIMO 가 map(1.0, 0.5, 30°) 에 있을 때: odom 자세 = odomInMap 거꾸로
        val robotMap = Pose2(1.0, 0.5, Math.toRadians(30.0))
        val robotOdom = odomInMap.inverse().apply(robotMap)
        val frame = Frame2.between(robotOdom, robotMap)          // scene.robot = home(=map) 자세 → odom→home
        val tap = Pose2(2.2, -0.7, 1.0)                           // 앱 지도에서 누른 곳 (home = map)
        val m = RosMsg.displayToMap(tap, frame, odomInMap)
        assertEquals(2.2, m.x, 1e-9); assertEquals(-0.7, m.y, 1e-9); assertEquals(1.0, m.yaw, 1e-9)
        val back = RosMsg.mapToDisplay(m, frame, odomInMap)
        assertEquals(2.2, back.x, 1e-9); assertEquals(-0.7, back.y, 1e-9)
        // scene 이 없으면(앱 지도 = odom) map 좌표는 odomInMap 만큼 옮겨짐
        val m2 = RosMsg.displayToMap(Pose2(0.0, 0.0, 0.0), Frame2(), odomInMap)
        assertEquals(0.4, m2.x, 1e-9); assertEquals(-0.25, m2.y, 1e-9); assertEquals(0.35, m2.yaw, 1e-9)
    }

    @Test fun messageShapes() {
        val g = RosMsg.goalMsg(Pose2(1.0, 2.0, Math.PI / 2))
        assertEquals("map", g.getJSONObject("header").getString("frame_id"))
        assertEquals(0, g.getJSONObject("header").getJSONObject("stamp").getInt("sec"))
        assertEquals(Math.sqrt(0.5), g.getJSONObject("pose").getJSONObject("orientation").getDouble("z"), 1e-9)
        val c = RosMsg.initialPoseMsg(Pose2(0.0, 0.0, 0.0)).getJSONObject("pose").getJSONArray("covariance")
        assertEquals(36, c.length()); assertEquals(0.25, c.getDouble(0), 0.0); assertEquals(0.25, c.getDouble(7), 0.0); assertEquals(0.07, c.getDouble(35), 0.0)
    }
}

/** 가짜 LIMO + 앱 rosbridge 로 실제 보내기: /goal_pose 로 보내면 그 자리에 가고, /plan·map_to_odom 이 오는지 (LIMO_WS 있을 때만) */
class GoalLiveTest {
    @Test fun goalAndInitialPoseThroughBridge() {
        val target = System.getenv("LIMO_WS"); assumeTrue("LIMO_WS 없음: 건너뜀", target != null)
        val log = File(System.getenv("FAKE_LOG") ?: "/tmp/limo_remote_fake.log")
        val (h, p) = target!!.split(":")
        val b = RosBridge(CoroutineScope(SupervisorJob() + Dispatchers.IO))
        var odom: Pose2? = null; var m2o: Frame2? = null; var planN = 0; var planFrame = ""
        b.advertise(Topics.GOAL_POSE, Topics.POSE_STAMPED); b.advertise(Topics.INITIAL_POSE, Topics.POSE_COV_STAMPED)
        b.subscribe(Topics.POSE, Topics.ODOM, 100) { odom = RosMsg.pose(it) }
        b.subscribe(Topics.MAP_TO_ODOM, Topics.POSE_STAMPED, 100) { m -> RosMsg.poseStamped(m)?.let { m2o = Frame2(it.x, it.y, it.yaw) } }
        b.subscribe(Topics.PLAN, Topics.PATH, 100) { planFrame = RosMsg.frameId(it); planN = RosMsg.path(it).size }
        b.connect(h, p.toInt())
        val end0 = System.currentTimeMillis() + 6000
        while ((odom == null || m2o == null) && System.currentTimeMillis() < end0) Thread.sleep(50)
        assertTrue("odom·map_to_odom 안 옴", odom != null && m2o != null)
        Thread.sleep(800)
        // 1) 위치 맞추기: map (0.5, 0.2, 0)
        assertTrue(b.publish(Topics.INITIAL_POSE, RosMsg.initialPoseMsg(Pose2(0.5, 0.2, 0.0))))
        Thread.sleep(600)
        val inMap = { m2o!!.apply(odom!!) }
        assertEquals(0.5, inMap().x, 0.05); assertEquals(0.2, inMap().y, 0.05)
        assertTrue("공분산이 안 닿음", log.readText().contains("cov 0.25 0.25 0.07"))
        // 2) 목표: map (1.3, -0.4, 90°) → 가서 닿아야 함
        val goal = Pose2(1.3, -0.4, Math.PI / 2)
        assertTrue(b.publish(Topics.GOAL_POSE, RosMsg.goalMsg(goal)))
        Thread.sleep(1200)
        assertEquals("map", planFrame); assertTrue("경로 안 옴", planN > 2)
        val end = System.currentTimeMillis() + 15000
        while (System.currentTimeMillis() < end && Math.hypot(inMap().x - goal.x, inMap().y - goal.y) > 0.05) Thread.sleep(100)
        val at = inMap()
        println("목표 닿음: map (%.2f, %.2f, %.0f°)".format(at.x, at.y, Math.toDegrees(at.yaw)))
        assertEquals(1.3, at.x, 0.05); assertEquals(-0.4, at.y, 0.05)
        b.disconnect()
    }
}
