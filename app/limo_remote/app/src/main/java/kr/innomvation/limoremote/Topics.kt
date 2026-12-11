package kr.innomvation.limoremote

/**
 * 앱이 쓰는 ROS 토픽 약속. LIMO 쪽 앱 전용 rosbridge(limo/rosbridge_app.launch.xml)의 허용 목록과 같아야 한다.
 * 보내기: 주문·비상 정지 / 받기: 진행 상태·음성 안내 문장
 */
object Topics {
    const val ORDER = "/ts/order"               // std_msgs/String  "1번 테이블 2명"
    const val HOME_ORDER = "home"               // /ts/order 로 보내면 BT 가 출발 자리로 돌아감
    const val STOP = "/ts/demo/stop"            // std_msgs/Empty   (실행기 demo_runner.py 가 이미 받음)
    const val STATUS = "/ts/demo/status"        // std_msgs/String  JSON (제안, 아래 DemoStatus)
    const val BT_STATUS = "/ts/status"          // std_msgs/String  BT 진행 문장 한 줄 (12/11: 실행기 대신 BT, BtStatus.kt 가 해석)
    const val SAY = "/ts/say"                   // std_msgs/String  음성으로 말한 문장
    const val POSE = "/odometry/filtered"       // nav_msgs/Odometry  LIMO 자세 (실행기 pose_topic 과 같음, 출발 자리 home 기준)
    const val SCAN = "/scan"                    // sensor_msgs/LaserScan  라이다 (벽·장애물 점)
    const val ASSIGN = "/ts/demo/assign"        // std_msgs/String  JSON {"table1":"tA","table2":"tB"} 식탁 번호 지정 (앱 → 실행기)
    const val SCENE = "/ts/demo/scene"          // std_msgs/String  JSON 식기함·식탁 위치·갈 곳 (제안, 아래 Scene)
    const val MARKERS = "/ts/demo/markers"      // visualization_msgs/MarkerArray  RViz 와 같은 표시용 도형 (odom 틀, 실행기 2 Hz)
    const val ARM_MARKERS = "/ts/arm/object_markers"   // visualization_msgs/MarkerArray  팔 세션의 식기 도형
    const val FURNITURE_MARKERS = "/ts/localizer/furniture_markers"   // MarkerArray  위치 추정 노드가 아는 가구 (실행기 꺼져도 1 Hz)
    const val NAV_GOAL = "/ts/nav/goal"          // geometry_msgs/PoseStamped (frame odom)  자체 실행기 목표 (리드 11/23: Nav2 대신)
    const val NAV_GOAL_STATUS = "/ts/nav/goal/status"   // String JSON {state: going|done|failed|canceled, goal, why}
    const val GOAL_POSE = "/goal_pose"          // geometry_msgs/PoseStamped (frame map)  Nav2 목표 (RViz 2D Goal Pose 와 같음)
    const val INITIAL_POSE = "/initialpose"     // geometry_msgs/PoseWithCovarianceStamped (frame map)  위치 맞추기 (RViz 2D Pose Estimate)
    const val ARM_OBJECTS = "/ts/arm/objects"       // String JSON  팔이 식기함 사진에서 본 물체 (Fetch.kt)
    const val SCAN_PHOTO = "/ts/arm/scan_photo"     // CompressedImage  마지막 식기함 사진 (latched, 1 s 에 한 번만 받음)
    const val FETCH = "/ts/fetch"                   // String JSON  새로 찍기·배달 요청 (앱 → 실행기)
    const val FETCH_STATUS = "/ts/fetch/status"     // String JSON  요청 진행 (실행기 → 앱)
    const val COMPRESSED = "sensor_msgs/CompressedImage"
    const val MAP_TO_ODOM = "/ts/localizer/map_to_odom"   // geometry_msgs/PoseStamped (frame map) = TF map→odom, 2 Hz. map 틀 경로를 odom 으로
    const val LOC_STATE = "/ts/localizer/state"   // String JSON  위치 추정 상태 (source: furniture|restore|start|initialpose, seq, lost …)
    const val ARM_STATUS = "/ts/arm/status"     // String JSON  팔 데몬 상태 (alive, busy, locked, alarm, phase, g …), 1~5 Hz
    // 12/11: 가구 다시 찾기 (ts_furniture_finder, 지금 자리에서 보이는 것만, 돌지 않음) → 제안 → 확인해야 지도 파일에 저장
    const val FURN_RELEARN = "/ts/furniture/relearn_req"   // String (내용 안 봄)  앱 → LIMO
    const val FURN_CONFIRM = "/ts/furniture/confirm"       // String JSON {accept, proposal_id}  앱 → LIMO
    const val FURN_STATUS = "/ts/furniture/status"         // String JSON {state, message, proposal_id …}  LIMO → 앱 (latched)
    const val HUMAN_OK = "/ts/human_ok"          // String  사람이 확인함: 든 물건을 받음·잠금 풂 (앱 → BT·팔 다리)
    const val PLAN = "/plan"                    // nav_msgs/Path  RViz 와 같은 이동 경로

    const val ODOM = "nav_msgs/Odometry"
    const val LASER = "sensor_msgs/LaserScan"
    const val MARKER_ARRAY = "visualization_msgs/MarkerArray"
    const val PATH = "nav_msgs/Path"
    const val POSE_STAMPED = "geometry_msgs/PoseStamped"
    const val POSE_COV_STAMPED = "geometry_msgs/PoseWithCovarianceStamped"

    const val STRING = "std_msgs/String"
    const val EMPTY = "std_msgs/Empty"

    const val DEFAULT_PORT = 9093
    const val MAX_TABLE = 2                     // 시연은 식탁 2개 (리드 11/19)
    val PEOPLE = listOf(1, 2)                   // 식탁을 붙여도 인원은 1·2 (합치기는 '붙어 있는 상황 대처' 시험, 리드 11/19)

    /** 시뮬·BT 와 같은 주문 문장 형식 (scenario_runner.py 가 "1번 테이블 2명" 을 읽는다). */
    fun orderText(table: Int, people: Int): String {
        require(table in 1..MAX_TABLE) { "테이블은 1~$MAX_TABLE" }
        require(people in PEOPLE) { "인원은 $PEOPLE" }
        return "${table}번 테이블 ${people}명"
    }

    /** 차릴 수 있는 물건. 순서 = BT 우선순위 (접시 → 컵 → 숟가락 → 젓가락). key 는 BT 의 영어 이름. */
    data class Item(val key: String, val ko: String, val icon: String)
    val ITEMS = listOf(Item("plate", "접시", "🍽️"), Item("cup", "컵", "🥤"), Item("spoon", "숟가락", "🥄"), Item("chopsticks", "젓가락", "🥢"))

    /**
     * 물건을 골라 보내는 주문: "1번 테이블 1명 plate,cup". BT 는 숫자 뒤의 물건 이름만 차린다 (11/26 메인 세션 형식).
     * 고른 순서와 상관없이 우선순위 순서로 붙이고, 모두 고르면 네 개를 다 적는다 (BT 기본 목록이 줄어 있어도 네 개를 하게).
     * 물건 이름을 모르는 옛 BT 는 숫자만 읽으므로 그대로 동작한다.
     */
    fun orderText(table: Int, people: Int, items: Set<String>): String {
        val keys = ITEMS.map { it.key }.filter { it in items }
        require(keys.isNotEmpty()) { "물건을 하나 이상 고르세요" }
        return orderText(table, people) + " " + keys.joinToString(",")
    }

    /** 사람이 읽는 물건 목록: "접시·컵" */
    fun itemsKo(items: Set<String>): String = ITEMS.filter { it.key in items }.joinToString("·") { it.ko }
}
