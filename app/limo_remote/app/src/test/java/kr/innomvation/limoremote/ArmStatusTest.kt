package kr.innomvation.limoremote

import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Test

class ArmStatusTest {
    @Test fun parsesRealDaemonStatus() {
        val s = ArmStatus.parse("""{"ok": true, "alive": true, "busy": false, "locked": true, "phase": "drive", "lean": true, "g": 0.474,
            "alarm": {"state": "ok", "reasons": [], "temp_max_c": 37}}""")!!
        assertEquals("주행", s.phaseKo); assertEquals("잠김", s.armKo); assertEquals(37, s.tempMaxC)
    }
    @Test fun alarmWins() {
        assertEquals("경보", ArmStatus.parse("""{"alive": true, "busy": true, "alarm": {"state": "warn"}}""")!!.armKo)
    }
    @Test fun garbage() { assertNull(ArmStatus.parse("nope")) }
}
