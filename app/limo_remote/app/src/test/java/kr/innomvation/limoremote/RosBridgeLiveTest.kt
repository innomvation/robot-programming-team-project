package kr.innomvation.limoremote

import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.SupervisorJob
import org.json.JSONObject
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Assume.assumeTrue
import org.junit.Test
import java.util.concurrent.CopyOnWriteArrayList

/**
 * 진짜 rosbridge + 가짜 LIMO(limo/fake_limo.py) 상대로 하는 시험. 환경변수 LIMO_WS=127.0.0.1:9093 일 때만 돈다.
 * 확인하는 것: 주문·정지가 가짜 LIMO 에 닿는지(가짜가 /ts/say 로 되돌려 줌), 상태를 받는지, 끊겼다 다시 붙는지.
 */
class RosBridgeLiveTest {
    private fun waitFor(ms: Long, cond: () -> Boolean): Boolean {
        val end = System.currentTimeMillis() + ms
        while (System.currentTimeMillis() < end) { if (cond()) return true; Thread.sleep(50) }
        return cond()
    }

    @Test fun roundTrip() {
        val target = System.getenv("LIMO_WS")
        assumeTrue("LIMO_WS 없음: 건너뜀", target != null)
        val (host, port) = target!!.split(":")
        val scope = CoroutineScope(SupervisorJob() + Dispatchers.IO)
        val b = RosBridge(scope)
        val said = CopyOnWriteArrayList<String>()
        val status = CopyOnWriteArrayList<String>()
        b.advertise(Topics.ORDER, Topics.STRING)
        b.advertise(Topics.STOP, Topics.EMPTY)
        b.subscribe(Topics.SAY, Topics.STRING) { said += it.optString("data") }
        b.subscribe(Topics.STATUS, Topics.STRING) { status += it.optString("data") }
        b.connect(host, port.toInt())
        assertTrue("연결 안 됨: ${b.error.value}", waitFor(5000) { b.conn.value == RosBridge.Conn.CONNECTED })
        Thread.sleep(1000)   // advertise·subscribe 가 ROS 쪽에 퍼질 시간

        assertTrue(b.publish(Topics.ORDER, JSONObject().put("data", Topics.orderText(1, 1))))
        assertTrue("주문 안 닿음: $said", waitFor(5000) { said.any { it.contains("1번 테이블 1명") } })
        assertTrue("진행 중 상태 안 옴: $status", waitFor(5000) { status.any { DemoStatus.parse(it).state == "running" } })

        assertTrue(b.publish(Topics.STOP, JSONObject()))
        assertTrue("정지 안 닿음: $said", waitFor(5000) { said.any { it.contains("정지") } })

        b.disconnect()
        assertEquals(RosBridge.Conn.DISCONNECTED, b.conn.value)
        assertTrue("끊긴 뒤 보내기가 성공하면 안 됨", !b.publish(Topics.STOP, JSONObject()))
        b.connect(host, port.toInt())
        assertTrue("다시 연결 안 됨", waitFor(5000) { b.conn.value == RosBridge.Conn.CONNECTED })
        b.disconnect()
    }
}
