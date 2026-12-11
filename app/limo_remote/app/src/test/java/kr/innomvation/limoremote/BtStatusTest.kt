package kr.innomvation.limoremote

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Test

/** BT /ts/status 문장 → 진행 카드. 문장은 12/11 BT 흉내 서버 시험 (test_mock.sh, 1번 테이블 2명) 의 실제 로그. */
class BtStatusTest {
    private fun lines() = javaClass.classLoader!!.getResource("bt_mock_1211.txt").readText().lines().filter { it.isNotBlank() }

    @Test
    fun wholeMockRun() {
        val p = BtProgress()
        var s = DemoStatus()
        val seen = mutableListOf<Pair<String, String>>()
        for (l in lines()) {
            s = p.feed(l)
            if (s.state == "running") seen += s.item to s.step
        }
        assertEquals("done", s.state)
        assertEquals(8, s.done.size)
        assertEquals(0, s.left.size)
        assertEquals(1f, s.fraction)
        assertFalse(s.heartbeat)
        // 물건마다 식기함 → 집기 → 식탁 → 놓기 순서가 보인다
        for (item in listOf("plate", "cup", "spoon", "chopsticks"))
            for (step in listOf("holder", "pick", "table", "place"))
                assert(seen.contains(item to step)) { "$item $step 가 안 보임" }
    }

    @Test
    fun startAndProgress() {
        val p = BtProgress()
        p.feed("주문: 테이블 1, 1자리 → 작업 4개 (plate, cup, spoon, chopsticks)")
        var s = p.feed("작업 시작: cup → table1_seat1 (남은 작업 2개)")
        assertEquals("running", s.state); assertEquals("cup", s.item); assertEquals("holder", s.step)
        s = p.feed("작업 성공: cup → table1_seat1")
        assertEquals(1, s.done.size); assertEquals(3, s.left.size); assertEquals(0.25f, s.fraction)
        s = p.feed("작업 포기: spoon → table1_seat1 (못 찾음), 다음 작업으로")
        assertEquals(listOf("spoon"), s.failed)
    }

    @Test
    fun stopAndFailedEnd() {
        val p = BtProgress()
        p.feed("주문: 테이블 1, 1자리 → 작업 1개 (plate)")
        assertEquals("stopped", p.feed("정지 요청 (/ts/demo/stop) → 하던 동작을 모두 취소하고 이 주문을 끝냄 (다시 시도 없음)").state)
        val q = BtProgress()
        q.feed("주문: 테이블 1, 1자리 → 작업 1개 (plate)")
        val s = q.feed("MISSION_DONE 주문 \"1 1\": 성공 0개, 실패 1개, 56 s, 점수 0, 도움 요청 0회, 리플랜 0회, 중단: 팔 정리 실패(팔 접기) | 실패: plate@table1_seat1(x)")
        assertEquals("failed", s.state); assertEquals("팔 정리 실패(팔 접기)", s.error)
        // 든 채 끝남 → 손으로 받았어요 버튼, 사람 확인 뒤 사라짐
        val h = BtProgress()
        h.feed("주문: 테이블 1, 1자리 → 작업 1개 (cup)")
        var x = h.feed("MISSION_DONE 주문 \"1번 테이블 1명 cup\": 성공 0개, 실패 1개, 103 s, 점수 50, 도움 요청 0회, 리플랜 0회, 중단: cup 을 든 채 놓지 못함 → 남은 작업 끝냄")
        assertEquals("failed", x.state); assertEquals(true, x.held)
        x = h.feed("주문: 테이블 1, 1자리 → 작업 1개 (cup)"); assertEquals(true, x.held)
        x = h.feed("사람 확인 받음 → 잠금 풂 (이유였던 것: x)"); assertEquals(false, x.held)
    }
}
