package kr.innomvation.limoremote

import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.SupervisorJob
import org.json.JSONObject
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertTrue
import org.junit.Assume.assumeTrue
import org.junit.Test
import java.util.concurrent.CopyOnWriteArrayList

/** 팔 세션 /ts/arm/objects 형식(11/19 밤)과 /ts/fetch/status 읽기 */
class FetchTest {
    @Test fun objectsFromArmSession() {
        val js = """{"t":1795,"frame":"odom","photo":"scan_211031_overview.jpg","objects":[
          {"id":"paper_cup#1","kind":"paper_cup","name":"종이컵","conf":0.75,"xyz":[1,2,0.09],"state":"seen","where":"holder",
           "photo":"scan_211031_overview.jpg","box_px":[98,208,239,362],"reach":{"ok":true,"along_x_m":0.0,"along_x_to_taught_m":-0.06},"age_s":3.1},
          {"id":"paper_cup#4","kind":"paper_cup","name":"종이컵","conf":0.63,"state":"seen","where":"holder","box_px":[489,2,599,136],"reach":{"ok":false,"along_x_m":0.48}},
          {"id":"plate#9","name":"접시","state":"held","where":"gripper"}]}"""
        val o = ArmObjects.parse(js)!!
        assertEquals(3, o.objects.size)
        assertEquals(listOf(98, 208, 239, 362), o.objects[0].box)
        assertEquals(true, o.objects[0].reachOk); assertEquals(false, o.objects[1].reachOk); assertEquals(0.48, o.objects[1].alongX!!, 1e-9)
        assertEquals("scan_211031_overview.jpg", o.objects[1].photo)     // 물체에 없으면 바깥 photo
        assertEquals(listOf("paper_cup#1", "paper_cup#4"), o.objects.filter { it.pickable }.map { it.id })
        assertEquals("plate", o.objects[2].kind)
    }

    @Test fun statusAndRequests() {
        val s = FetchStatus.parse("""{"req":"app-1","state":"running","stage":"pick","object":"paper_cup#1","table":2}""")!!
        assertTrue(s.busy); assertEquals("fetch", s.cmd); assertEquals(2, s.table)
        assertEquals("종이컵 → 2번 테이블 · 집는 중", s.text { "종이컵" })
        val sc = FetchStatus.parse("""{"req":"app-2","cmd":"scan","state":"rejected","stage":"","reason":"다른 일을 하는 중"}""")!!
        assertTrue(sc.finished); assertEquals("사진 찍기 · 못 함 (다른 일을 하는 중)", sc.text { it })
        val fl = FetchStatus.parse("""{"req":"a","state":"failed","stage":"pick","reason":"still_unreachable","next":"other","object":"x","table":1}""")!!
        assertEquals("컵 → 1번 테이블 · 실패 (옮겨 섰는데도 닿지 않음) → 다른 물체로", fl.text { "컵" })
        assertEquals("컵 → 1번 테이블 · 실패 (new_code)", FetchStatus.parse("""{"req":"a","state":"failed","reason":"new_code","table":1}""")!!.text { "컵" })
        val f = FetchStatus.fetchReq("r", "paper_cup#1", 1)
        assertEquals("fetch", f.getString("cmd")); assertEquals("paper_cup#1", f.getString("object")); assertEquals(1, f.getInt("table"))
        assertEquals("scan", FetchStatus.scanReq("r").getString("cmd"))
    }

    @Test fun photoBase64() {
        val b = Photo.bytes(JSONObject("""{"header":{"frame_id":"p.jpg"},"format":"jpeg","data":"/9j/AA=="}"""))!!
        assertEquals("p.jpg", b.first); assertEquals(0xFF.toByte(), b.second[0]); assertEquals(4, b.second.size)
    }
}

/** 가짜 LIMO 로 실제 흐름: 새로 찍기 → 사진·목록, 안 닿는 물체·접시 거절, 종이컵 배달 → 끝 (LIMO_WS 있을 때만) */
class FetchLiveTest {
    @Test fun scanThenFetchThroughBridge() {
        val target = System.getenv("LIMO_WS"); assumeTrue("LIMO_WS 없음: 건너뜀", target != null)
        val (h, p) = target!!.split(":")
        val b = RosBridge(CoroutineScope(SupervisorJob() + Dispatchers.IO))
        var objs = ArmObjects(); var photo: Pair<String, ByteArray>? = null
        val st = CopyOnWriteArrayList<FetchStatus>()
        b.advertise(Topics.FETCH, Topics.STRING)
        b.subscribe(Topics.ARM_OBJECTS, Topics.STRING, 200) { m -> ArmObjects.parse(m.optString("data"))?.let { objs = it } }
        b.subscribe(Topics.SCAN_PHOTO, Topics.COMPRESSED, 1000) { m -> photo = Photo.bytes(m) }
        b.subscribe(Topics.FETCH_STATUS, Topics.STRING) { m -> FetchStatus.parse(m.optString("data"))?.let { st += it } }
        b.connect(h, p.toInt())
        val t0 = System.currentTimeMillis()
        while (b.conn.value != RosBridge.Conn.CONNECTED && System.currentTimeMillis() - t0 < 5000) Thread.sleep(50)
        Thread.sleep(1000)
        fun send(o: JSONObject) = assertTrue(b.publish(Topics.FETCH, JSONObject().put("data", o.toString())))
        fun waitEnd(req: String, ms: Long): FetchStatus? {
            val end = System.currentTimeMillis() + ms
            while (System.currentTimeMillis() < end) { st.lastOrNull { it.req == req && it.finished }?.let { return it }; Thread.sleep(100) }
            return null
        }
        // 1) 새로 찍기
        send(FetchStatus.scanReq("t-scan"))
        val s1 = waitEnd("t-scan", 10000); assertEquals("done", s1?.state)
        assertTrue("찍는 중 단계가 안 옴", st.any { it.req == "t-scan" && it.stage == "scan" })
        val end = System.currentTimeMillis() + 4000
        while ((photo == null || objs.objects.isEmpty()) && System.currentTimeMillis() < end) Thread.sleep(100)
        assertNotNull("사진 안 옴", photo); assertTrue("사진이 jpeg 아님", photo!!.second.size > 1000 && photo!!.second[0] == 0xFF.toByte())
        assertEquals("목록 사진 이름과 사진이 다름", photo!!.first, objs.photo)
        // 2) 안 닿는 물체 · 접시 → 거절과 이유
        send(FetchStatus.fetchReq("t-far", "paper_cup#4", 1)); assertEquals("rejected", waitEnd("t-far", 3000)?.state)
        send(FetchStatus.fetchReq("t-plate", "plate#1", 1))
        val pl = waitEnd("t-plate", 3000); assertEquals("rejected", pl?.state); assertTrue(pl!!.reason.contains("접시"))
        // 3) 종이컵 → 1번 테이블
        Thread.sleep(500)
        val t1 = System.currentTimeMillis()
        send(FetchStatus.fetchReq("t-cup", "paper_cup#1", 1))
        val done = waitEnd("t-cup", 20000)
        assertEquals("done", done?.state); assertEquals("paper_cup#1", done!!.obj); assertEquals(1, done.table)
        val stages = st.filter { it.req == "t-cup" && it.state == "running" }.map { it.stage }.distinct()
        assertEquals(listOf("to_holder", "pick", "to_table", "place"), stages)
        Thread.sleep(1200)
        assertFalse("놓은 컵이 아직 목록에 있음", objs.objects.any { it.id == "paper_cup#1" && it.pickable })
        println("배달 끝: ${System.currentTimeMillis() - t1} ms, 단계 $stages")
        b.disconnect()
    }
}
