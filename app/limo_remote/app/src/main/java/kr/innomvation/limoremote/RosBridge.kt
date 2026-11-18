package kr.innomvation.limoremote

import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Job
import kotlinx.coroutines.delay
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.launch
import okhttp3.OkHttpClient
import okhttp3.Request
import okhttp3.Response
import okhttp3.WebSocket
import okhttp3.WebSocketListener
import org.json.JSONObject
import java.util.concurrent.TimeUnit

/**
 * rosbridge(웹소켓, JSON) 연결 하나.
 * - 끊기면 0.5·1·2·2… 초 간격으로 계속 다시 붙는다 (disconnect() 를 부를 때까지). reconnectNow() 는 기다리지 않고 바로.
 * - 다시 붙으면 advertise·subscribe 를 저절로 다시 보낸다.
 * - 2 초마다 ping 을 보내, 와이파이가 조용히 끊긴 것도 4 초쯤 안에 알아챈다 (데스크탑 시험: ping 3 s 일 때 5.9 s).
 * 안드로이드에 기대지 않는 순수 Kotlin 이라 데스크탑 단위 시험에서도 그대로 돈다.
 */
class RosBridge(
    private val scope: CoroutineScope,
    private val client: OkHttpClient = OkHttpClient.Builder()
        .pingInterval(2, TimeUnit.SECONDS)
        .connectTimeout(3, TimeUnit.SECONDS)
        .build(),
) {
    enum class Conn { DISCONNECTED, CONNECTING, CONNECTED }

    private val _conn = MutableStateFlow(Conn.DISCONNECTED)
    val conn: StateFlow<Conn> = _conn
    private val _error = MutableStateFlow<String?>(null)
    val error: StateFlow<String?> = _error

    private val lock = Any()
    private val advertised = linkedMapOf<String, String>()                       // 토픽 -> 타입
    private class Sub(val type: String, val throttleMs: Int, val onMsg: (JSONObject) -> Unit)
    private val subs = linkedMapOf<String, Sub>()                                 // 토픽 -> 구독 정보
    private var ws: WebSocket? = null
    private var url: String? = null
    private var gen = 0                // 연결 세대: 옛 연결에서 늦게 온 콜백은 무시
    private var attempt = 0
    private var retryJob: Job? = null

    val currentUrl: String? get() = synchronized(lock) { url }

    fun connect(host: String, port: Int) {
        synchronized(lock) {
            url = "ws://${host.trim()}:$port"
            retryJob?.cancel()
            ws?.cancel()
            attempt = 0
            openLocked()
        }
    }

    fun disconnect() {
        synchronized(lock) {
            url = null
            gen++
            retryJob?.cancel()
            ws?.close(1000, "bye")
            ws = null
        }
        _conn.value = Conn.DISCONNECTED
    }

    fun advertise(topic: String, type: String) {
        synchronized(lock) {
            advertised[topic] = type
            if (_conn.value == Conn.CONNECTED) ws?.send(advertiseJson(topic, type))
        }
    }

    /** throttleMs > 0 이면 rosbridge 가 그 간격보다 자주 보내지 않는다 (자세·라이다처럼 빠른 토픽이 와이파이를 다 쓰지 않게). */
    fun subscribe(topic: String, type: String, throttleMs: Int = 0, onMsg: (JSONObject) -> Unit) {
        synchronized(lock) {
            subs[topic] = Sub(type, throttleMs, onMsg)
            if (_conn.value == Conn.CONNECTED) ws?.send(subscribeJson(topic, type, throttleMs))
        }
    }

    /** 끊겨 있으면 다음 재시도를 기다리지 않고 바로 다시 붙어 본다 (비상 정지를 눌렀을 때). */
    fun reconnectNow() {
        synchronized(lock) {
            if (url == null || _conn.value == Conn.CONNECTED) return
            retryJob?.cancel()
            ws?.cancel()
            openLocked()
        }
    }

    /** 연결돼 있어 보낼 큐에 넣었으면 true. 끊겨 있으면 false (호출한 쪽이 사용자에게 알려야 함). */
    fun publish(topic: String, msg: JSONObject): Boolean = synchronized(lock) {
        val w = ws
        if (_conn.value != Conn.CONNECTED || w == null) return false
        w.send(JSONObject().put("op", "publish").put("topic", topic).put("msg", msg).toString())
    }

    private fun openLocked() {
        val u = url ?: return
        val myGen = ++gen
        _conn.value = Conn.CONNECTING
        ws = try {
            client.newWebSocket(Request.Builder().url(u).build(), Listener(myGen))
        } catch (e: IllegalArgumentException) {      // 주소 형식이 틀림: 다시 시도해도 소용없음
            _error.value = "주소가 이상합니다: $u"
            _conn.value = Conn.DISCONNECTED
            null
        }
    }

    private fun scheduleRetryLocked() {
        if (url == null) return
        val wait = minOf(500L shl minOf(attempt, 3), 2000L)
        attempt++
        retryJob?.cancel()
        retryJob = scope.launch {
            delay(wait)
            synchronized(lock) { if (url != null) openLocked() }
        }
    }

    private inner class Listener(private val myGen: Int) : WebSocketListener() {
        override fun onOpen(webSocket: WebSocket, response: Response) {
            synchronized(lock) {
                if (myGen != gen) return
                attempt = 0
                _error.value = null
                _conn.value = Conn.CONNECTED
                advertised.forEach { (t, ty) -> webSocket.send(advertiseJson(t, ty)) }
                subs.forEach { (t, sub) -> webSocket.send(subscribeJson(t, sub.type, sub.throttleMs)) }
            }
        }

        override fun onMessage(webSocket: WebSocket, text: String) {
            val o = try { JSONObject(text) } catch (e: Exception) { return }
            when (o.optString("op")) {
                "publish" -> {
                    val cb = synchronized(lock) { if (myGen != gen) null else subs[o.optString("topic")]?.onMsg }
                    cb?.invoke(o.optJSONObject("msg") ?: JSONObject())
                }
                "status" -> if (o.optString("level") == "error") _error.value = o.optString("msg")   // 허용 목록 밖 토픽 등
            }
        }

        override fun onClosing(webSocket: WebSocket, code: Int, reason: String) {
            webSocket.close(1000, null)
        }

        override fun onFailure(webSocket: WebSocket, t: Throwable, response: Response?) = lost("연결 실패: ${t.message ?: t.javaClass.simpleName}")
        override fun onClosed(webSocket: WebSocket, code: Int, reason: String) = lost("연결 닫힘 ($code)")

        private fun lost(why: String) {
            synchronized(lock) {
                if (myGen != gen) return
                ws = null
                _error.value = why
                _conn.value = Conn.DISCONNECTED
                scheduleRetryLocked()
            }
        }
    }

    companion object {
        fun advertiseJson(topic: String, type: String): String =
            JSONObject().put("op", "advertise").put("topic", topic).put("type", type).toString()

        fun subscribeJson(topic: String, type: String, throttleMs: Int = 0): String {
            val o = JSONObject().put("op", "subscribe").put("topic", topic).put("type", type)
            if (throttleMs > 0) o.put("throttle_rate", throttleMs).put("queue_length", 1)   // 밀린 옛 메시지는 버리고 최신만
            return o.toString()
        }
    }
}
