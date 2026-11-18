package kr.innomvation.limoremote

import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.SupervisorJob
import org.json.JSONObject
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Assume.assumeTrue
import org.junit.Test
import java.io.File
import java.net.InetSocketAddress
import java.net.ServerSocket
import java.net.Socket
import java.util.concurrent.CopyOnWriteArrayList
import kotlin.concurrent.thread

/**
 * 와이파이 끊김을 흉내 내는 연결 신뢰성 시험. 진짜 rosbridge + 가짜 LIMO 가 있어야 돈다 (LIMO_WS=127.0.0.1:9093,
 * run_desktop_test.sh test 가 켬). 앱과 rosbridge 사이에 이 시험이 만든 중계기(Proxy)를 끼워 선을 자르거나 얼린다.
 *  - cut():    연결을 끊음 (와이파이 꺼짐·LIMO 재시작처럼 상대가 끊었다고 바로 알려 주는 경우)
 *  - freeze(): 연결은 둔 채 아무것도 안 넘김 (와이파이 범위를 벗어나 조용히 끊긴 경우) → ping 으로만 알 수 있음
 */
class RosBridgeReliabilityTest {
    private class Proxy(private val target: InetSocketAddress) {
        val server = ServerSocket(0)
        val port get() = server.localPort
        @Volatile var accepting = true
        @Volatile var frozen = false
        private val socks = CopyOnWriteArrayList<Socket>()

        init {
            thread(isDaemon = true) {
                while (!server.isClosed) {
                    val c = try { server.accept() } catch (e: Exception) { break }
                    if (!accepting) { c.close(); continue }
                    val u = try { Socket().apply { connect(target, 2000) } } catch (e: Exception) { c.close(); continue }
                    socks += c; socks += u
                    pipe(c, u); pipe(u, c)
                }
            }
        }

        private fun pipe(a: Socket, b: Socket) = thread(isDaemon = true) {
            val buf = ByteArray(16384)
            try {
                val i = a.getInputStream(); val o = b.getOutputStream()
                while (true) {
                    val n = i.read(buf); if (n < 0) break
                    while (frozen) Thread.sleep(20)          // 얼림: 받은 것을 넘기지 않음
                    o.write(buf, 0, n); o.flush()
                }
            } catch (e: Exception) { }
            try { a.close() } catch (e: Exception) { }
            try { b.close() } catch (e: Exception) { }
        }

        fun cut() { accepting = false; socks.forEach { try { it.close() } catch (e: Exception) { } }; socks.clear() }
        fun resume() { frozen = false; accepting = true }
        fun close() { cut(); server.close() }
    }

    private fun waitFor(ms: Long, cond: () -> Boolean): Boolean {
        val end = System.currentTimeMillis() + ms
        while (System.currentTimeMillis() < end) { if (cond()) return true; Thread.sleep(50) }
        return cond()
    }

    private class Rig(val proxy: Proxy, val b: RosBridge, val status: CopyOnWriteArrayList<DemoStatus>, val said: CopyOnWriteArrayList<String>)

    private fun rig(): Rig {
        val target = System.getenv("LIMO_WS")
        assumeTrue("LIMO_WS 없음: 건너뜀", target != null)
        val (h, p) = target!!.split(":")
        val proxy = Proxy(InetSocketAddress(h, p.toInt()))
        val b = RosBridge(CoroutineScope(SupervisorJob() + Dispatchers.IO))
        val status = CopyOnWriteArrayList<DemoStatus>(); val said = CopyOnWriteArrayList<String>()
        b.advertise(Topics.ORDER, Topics.STRING); b.advertise(Topics.STOP, Topics.EMPTY)
        b.subscribe(Topics.STATUS, Topics.STRING) { status += DemoStatus.parse(it.optString("data")) }
        b.subscribe(Topics.SAY, Topics.STRING) { said += it.optString("data") }
        b.connect("127.0.0.1", proxy.port)
        assertTrue("처음 연결 안 됨: ${b.error.value}", waitFor(5000) { b.conn.value == RosBridge.Conn.CONNECTED })
        assertTrue("상태 안 옴", waitFor(4000) { status.isNotEmpty() })
        return Rig(proxy, b, status, said)
    }

    @Test fun cutThenReconnectRestoresSubscriptionsAndOrders() {
        val r = rig()
        r.proxy.cut()
        val t0 = System.currentTimeMillis()
        assertTrue("끊김을 못 알아챔", waitFor(5000) { r.b.conn.value != RosBridge.Conn.CONNECTED })
        println("끊김 알아채기: ${System.currentTimeMillis() - t0} ms")
        assertFalse("끊긴 동안 보내기가 성공하면 안 됨", r.b.publish(Topics.STOP, JSONObject()))
        Thread.sleep(3000)                                   // 몇 번 다시 시도하게 둠
        r.proxy.resume()
        val t1 = System.currentTimeMillis()
        assertTrue("다시 연결 안 됨", waitFor(10000) { r.b.conn.value == RosBridge.Conn.CONNECTED })
        println("다시 붙기: ${System.currentTimeMillis() - t1} ms (재시도 간격 최대 2 s)")
        val seq0 = r.status.last().seq
        assertTrue("다시 붙은 뒤 상태 구독이 안 살아남", waitFor(4000) { r.status.last().seq > seq0 })
        Thread.sleep(800)                                    // advertise 가 ROS 쪽에 퍼질 시간
        assertTrue(r.b.publish(Topics.ORDER, JSONObject().put("data", "3번 테이블 1명")))   // 거절될 주문: 닿기만 확인
        assertTrue("다시 붙은 뒤 주문이 안 닿음", waitFor(5000) { r.status.any { it.rejected == "3번 테이블 1명" } })
        r.b.disconnect(); r.proxy.close()
    }

    @Test fun silentDropDetectedByPing() {
        val r = rig()
        r.proxy.frozen = true
        val t0 = System.currentTimeMillis()
        // OkHttp ping 3 s: 답이 없으면 연결 실패로 본다 → 조용히 끊겨도 몇 초 안에 빨간 "끊김"
        assertTrue("조용한 끊김을 못 알아챔", waitFor(12000) { r.b.conn.value != RosBridge.Conn.CONNECTED })
        println("조용한 끊김 알아채기: ${System.currentTimeMillis() - t0} ms")
        r.proxy.resume()
        assertTrue("풀린 뒤 다시 연결 안 됨", waitFor(12000) { r.b.conn.value == RosBridge.Conn.CONNECTED })
        r.b.disconnect(); r.proxy.close()
    }

    @Test fun emergencyStopAllThreeArriveAndStopQuickly() {
        val log = File(System.getenv("FAKE_LOG") ?: "/tmp/limo_remote_fake.log")
        assumeTrue("가짜 LIMO 로그 없음", log.exists())
        val r = rig()
        Thread.sleep(800)
        assertTrue(r.b.publish(Topics.ORDER, JSONObject().put("data", Topics.orderText(1, 1))))
        assertTrue("주문이 안 닿음", waitFor(5000) { r.status.any { it.state == "running" } })
        val before = Regex("stop received (\\d+)").findAll(log.readText()).lastOrNull()?.groupValues?.get(1)?.toInt() ?: 0
        val t0 = System.currentTimeMillis()
        repeat(3) { assertTrue(r.b.publish(Topics.STOP, JSONObject())); Thread.sleep(100) }   // 앱 비상 정지와 같은 방식
        assertTrue("정지 상태가 안 옴", waitFor(3000) { r.status.last().state == "stopped" })
        val ms = System.currentTimeMillis() - t0
        println("비상 정지 → stopped 상태 받기: $ms ms")
        assertTrue("정지가 너무 느림 ($ms ms)", ms < 1500)
        assertTrue("정지 3번이 다 안 닿음", waitFor(3000) {
            (Regex("stop received (\\d+)").findAll(log.readText()).lastOrNull()?.groupValues?.get(1)?.toInt() ?: 0) - before == 3
        })
        r.b.disconnect(); r.proxy.close()
    }
}

class RosBridgeReconnectNowTest {
    @Test fun reconnectNowWithoutWaitingForBackoff() {
        val target = System.getenv("LIMO_WS")
        assumeTrue("LIMO_WS 없음: 건너뜀", target != null)
        val (h, p) = target!!.split(":")
        val b = RosBridge(CoroutineScope(SupervisorJob() + Dispatchers.IO))
        b.connect(h, 1)                                       // 닫힌 포트: 실패하고 재시도 대기
        Thread.sleep(1500)
        b.connect(h, p.toInt())                               // 주소를 바로잡고
        b.reconnectNow()                                      // 기다리지 않고 바로
        val t0 = System.currentTimeMillis()
        val end = t0 + 3000
        while (b.conn.value != RosBridge.Conn.CONNECTED && System.currentTimeMillis() < end) Thread.sleep(20)
        println("바로 다시 붙기: ${System.currentTimeMillis() - t0} ms")
        assertEquals(RosBridge.Conn.CONNECTED, b.conn.value)
        b.disconnect()
    }
}
