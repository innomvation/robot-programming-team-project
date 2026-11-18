package kr.innomvation.limoremote

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Test

class MapDataTest {
    @Test fun frameMatchesRobot() {
        // odom 원점이 home 의 (0.4, -0.25), 0.35 rad 에 있을 때: 같은 순간의 두 자세로 구한 변환이 다른 점도 맞게 옮겨야 함
        val f0 = Frame2(0.4, -0.25, 0.35)
        val odom = Pose2(1.0, 0.5, 0.2)
        val home = f0.apply(odom)
        val f = Frame2.between(odom, home)
        val other = Pose2(-0.7, 2.0, 1.0)
        val a = f.apply(other); val b = f0.apply(other)
        assertEquals(b.x, a.x, 1e-9); assertEquals(b.y, a.y, 1e-9); assertEquals(b.yaw, a.yaw, 1e-9)
    }

    @Test fun sceneRunnerFormat() {
        val sc = Scene.parse("""{"frame":"home","robot":{"x":1,"y":2,"yaw":0.5},
            "furniture":[{"id":"holder","kind":"holder","x":1.6,"y":1.35,"yaw":0,"w":0.6,"h":0.4,"confirmed":true},
                         {"id":"table2","x":2.9,"y":0.3,"yaw":0,"w":0.65,"h":0.61,"confirmed":false}],
            "goal":null,"path":[],"seq":3}""")!!
        assertEquals(2, sc.objects.size)
        assertEquals("식기함", sc.objects[0].label)
        assertEquals("table", sc.objects[1].kind); assertEquals("2번 식탁", sc.objects[1].label); assertFalse(sc.objects[1].confirmed)
        assertEquals(null, sc.goal)
        assertEquals(1.0, sc.robot!!.x, 1e-9)
    }

    @Test fun statusProgressFromLists() {
        val st = DemoStatus.parse("""{"state":"running","done":["plate"],"failed":[],"left":["cup","spoon","chopsticks"],"seq":57}""")
        assertEquals(0.25f, st.fraction!!, 1e-6f)
        assertEquals(57L, st.seq)
    }
}

class TableNumberTest {
    @Test fun tableIdsWithoutNumbers() {
        val sc = Scene.parse("""{"furniture":[{"id":"tA","kind":"table","x":1,"y":0,"w":0.6,"h":0.6,"number":null},
            {"id":"tB","kind":"table","x":2,"y":0,"w":0.6,"h":0.6,"number":2}]}""")!!
        assertEquals(null, sc.objects[0].number); assertEquals("식탁 ?", sc.objects[0].label)
        assertEquals(2, sc.objects[1].number); assertEquals("2번 식탁", sc.objects[1].label)
        org.junit.Assert.assertTrue(sc.objects[0].contains(1.2, 0.1))
        assertFalse(sc.objects[0].contains(1.6, 0.0))
    }

    @Test fun assignFromStatus() {
        assertEquals("needed", DemoStatus.parse("""{"state":"idle","message":"식탁 번호 지정 필요"}""").tableAssign)
        assertEquals("default", DemoStatus.parse("""{"state":"idle","table_assign":"default"}""").tableAssign)
    }
}

class MergedTableTest {
    @Test fun mergedTable() {
        val t = Scene.parse("""{"furniture":[{"id":"tAB","kind":"table","x":2.9,"y":-0.3,"w":1.3,"h":0.61,"number":1,"merged":true}]}""")!!.objects[0]
        org.junit.Assert.assertTrue(t.merged); assertEquals(1, t.number); assertEquals("1번 식탁", t.label)
    }

    @Test(expected = IllegalArgumentException::class) fun noFourPeople() { Topics.orderText(1, 4) }
}

class RunnerFormatTest {
    // 실행기 feature/limo-demo-runner 60affca 의 scene_json / set_status 그대로
    @Test fun runnerScene() {
        val sc = Scene.parse("""{"frame":"home","furniture":[
            {"id":"holder","number":null,"number_by":null,"merged":false,"kind":"holder","x":1.6,"y":1.35,"yaw":0.0,"w":0.6,"h":0.4,"confirmed":true},
            {"id":"tA","number":1,"number_by":"map","merged":false,"kind":"table","x":2.9,"y":-1.1,"yaw":0.0,"w":0.65,"h":0.61,"confirmed":false},
            {"id":"tB","number":null,"number_by":null,"merged":false,"kind":"table","x":2.9,"y":0.5,"yaw":0.0,"w":0.65,"h":0.61,"confirmed":false}],
            "goal":null,"path":[],"table_numbering":"map","assign":{},"home":null,"robot":null,"seq":3,"t":1.0}""")!!
        assertEquals("", sc.objects[0].numberBy)          // null 이 "null" 글자가 되면 안 됨
        assertEquals("맵", sc.objects[1].numberByKo)      // 실행기 c9be746: map = 맵에서 정한 번호 (기본)
        assertEquals(null, sc.objects[2].number)
        assertEquals(null, sc.robot)
    }

    @Test fun runnerTableAssignObject() {
        assertEquals("needed", DemoStatus.parse("""{"state":"idle","table_assign":{"needed":true,"default":false}}""").tableAssign)
        assertEquals("default", DemoStatus.parse("""{"state":"idle","table_assign":{"needed":false,"default":true}}""").tableAssign)
        assertEquals("", DemoStatus.parse("""{"state":"idle","table_assign":{"needed":false,"default":false}}""").tableAssign)
    }
}
