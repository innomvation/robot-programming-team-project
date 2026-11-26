package kr.innomvation.limoremote

import org.junit.Assert.assertEquals
import org.junit.Test

class LocStateTest {
    @Test fun restoreIsNotGood() {
        val s = LocState.parse("""{"x": -2.27, "source": "restore", "seq": 1, "furniture": 2}""")!!
        assertEquals("저장값 (안 맞춤)" to false, locSummary(s, 0, 1000))
    }
    @Test fun furnitureRecent() {
        val s = LocState.parse("""{"source": "furniture", "seq": 40}""")!!
        assertEquals("가구로 맞춤" to true, locSummary(s, 10_000, 15_000))
        assertEquals("가구로 맞춤 40초 전" to false, locSummary(s, 10_000, 50_000))
    }
    @Test fun lostWins() {
        assertEquals("길 잃음" to false, locSummary(LocState.parse("""{"source": "furniture", "lost": true}"""), 0, 0))
    }
}
