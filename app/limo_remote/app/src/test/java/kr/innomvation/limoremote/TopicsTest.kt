package kr.innomvation.limoremote

import org.junit.Assert.assertEquals
import org.junit.Test

class TopicsTest {
    @Test fun orderTextMatchesSimFormat() {
        assertEquals("1번 테이블 2명", Topics.orderText(1, 2))
        assertEquals("2번 테이블 1명", Topics.orderText(2, 1))
    }

    @Test(expected = IllegalArgumentException::class) fun tableOutOfRange() { Topics.orderText(3, 1) }   // 시연은 식탁 2개
    @Test(expected = IllegalArgumentException::class) fun peopleOutOfRange() { Topics.orderText(1, 3) }

    @Test fun statusJson() {
        val s = DemoStatus.parse("""{"state":"running","step":"pick","item":"cup","message":"컵 집는 중"}""")
        assertEquals("진행 중", s.stateKo); assertEquals("집기", s.stepKo); assertEquals("컵", s.itemKo)
        assertEquals("컵 집는 중", s.message)
    }

    @Test fun statusPlainText() {
        assertEquals("아무 글자", DemoStatus.parse("아무 글자").message)
    }
}
