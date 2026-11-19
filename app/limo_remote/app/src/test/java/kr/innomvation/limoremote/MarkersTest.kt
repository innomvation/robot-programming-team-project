package kr.innomvation.limoremote

import org.json.JSONObject
import org.junit.Assert.assertEquals
import org.junit.Test

/** 실행기 demo_runner.py markers() 가 rosbridge 로 내보내는 MarkerArray·/plan 모양 그대로 */
class MarkersTest {
    @Test fun markerArrayFromRunner() {
        val js = """{"markers":[
          {"action":3,"type":0,"ns":"","pose":{"position":{"x":0,"y":0,"z":0},"orientation":{"x":0,"y":0,"z":0,"w":1}}},
          {"action":0,"type":1,"ns":"furniture","id":0,"pose":{"position":{"x":1.5,"y":-0.4,"z":0.02},"orientation":{"x":0,"y":0,"z":0.7071068,"w":0.7071068}},
           "scale":{"x":0.8,"y":0.6,"z":0.07},"color":{"r":0.5,"g":0.5,"b":0.5,"a":0.9}},
          {"action":0,"type":9,"ns":"labels","id":0,"pose":{"position":{"x":1.5,"y":-0.4,"z":0.2},"orientation":{"x":0,"y":0,"z":0,"w":1}},
           "scale":{"x":0,"y":0,"z":0.08},"color":{"r":1,"g":1,"b":1,"a":1},"text":"식탁1"},
          {"action":0,"type":7,"ns":"x","pose":{"position":{"x":0,"y":0,"z":0}}}
        ]}"""
        val m = RosMsg.markers(JSONObject(js))
        assertEquals(2, m.size)                       // DELETEALL·모르는 모양(7) 빠짐
        assertEquals("cube", m[0].type); assertEquals(0.8, m[0].sx, 1e-9); assertEquals(Math.PI / 2, m[0].yaw, 1e-6)
        assertEquals("text", m[1].type); assertEquals("식탁1", m[1].text)
        val moved = m[0].moved(Frame2(1.0, 0.0, 0.0))
        assertEquals(2.5, moved.x, 1e-9)
    }

    @Test fun pathThinnedKeepsEnd() {
        val poses = (0 until 1000).joinToString(",") { """{"pose":{"position":{"x":${it * 0.01},"y":0},"orientation":{"w":1}}}""" }
        val p = RosMsg.path(JSONObject("""{"header":{"frame_id":"odom"},"poses":[$poses]}"""))
        assert(p.size in 300..400)
        assertEquals(9.99, p.last().x, 1e-9)
        assertEquals(0, RosMsg.path(JSONObject("{}")).size)
    }
}
