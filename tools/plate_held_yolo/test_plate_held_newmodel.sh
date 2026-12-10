#!/bin/bash
# 접시 집기 한 번 + 쥠 확인 프레임을 새 접시 YOLO (2차, 12/10 결과) 로 재 본다. 팔이 움직인다.
# LIMO 의 모델·설정·노드는 하나도 바꾸지 않는다. LIMO 는 아직 기존 1118 모델로 쥠을 판정하므로 "빈손" 이라고 보고
# 그리퍼를 열고 접어서 **접시가 떨어진다** (12/05, 12/07 과 같음). 필요한 건 그때 손목 노드가 저장한 쥠 확인 프레임이다.
# 순서: ① ~/limo_run/test_pick.sh plate (사전 점검 → 필요하면 reset.sh → 스캔·접근·모델 → 쥠 확인)
#       ② 쥠 확인 프레임·스캔 전체 사진·접근 시작 사진을 LIMO 에서 읽기만 해서 가져옴 (/tmp/ts_vision)
#       ③ 기존 1118 / 새 2차 / 1차 모델로 각각 재서 비교 (~/limo_run/eval_held_frames.py, 쥠 규칙은 LIMO 와 같음: conf>=0.25, 화면 12 %)
# 사용법:  bash ~/limo_run/test_plate_held_newmodel.sh
#   사전 점검만 (팔 안 움직임):  PRECHECK_ONLY=1 bash ~/limo_run/test_plate_held_newmodel.sh
#   분석만 다시 (팔 안 움직임):  ANALYZE_ONLY=~/limo_run/pick_plate_1207_112020 RID=pk112020 bash ~/limo_run/test_plate_held_newmodel.sh
LIMO=wego@100.74.196.60
PY=$HOME/act_infer_venv/bin/python
fetch() { timeout 60 tailscale ssh $LIMO "docker exec physical_ai_server cat /tmp/ts_vision/$1" 2>/dev/null > "$2"; [ -s "$2" ] || { rm -f "$2"; return 1; }; }

if [ -n "$ANALYZE_ONLY" ]; then
    OUT=${ANALYZE_ONLY%/}; RID=${RID:?ANALYZE_ONLY 일 때는 RID (예: pk112020) 필요}
    echo "== (분석만) 폴더 $OUT, id $RID"
else
    LOG=$(mktemp)
    bash $HOME/limo_run/test_pick.sh plate 2>&1 | tee "$LOG"
    [ "$PRECHECK_ONLY" = "1" ] && exit 0
    RID=$(grep -o 'id pk[0-9]*' "$LOG" | head -1 | cut -d' ' -f2)
    OUT=$(ls -dt $HOME/limo_run/pick_plate_* 2>/dev/null | head -1)
    [ -z "$RID" ] && { echo "!! 집기를 시작하지 못함 (위 로그 확인) → 분석할 것 없음"; exit 1; }
fi

echo; echo "== A. 쥠 확인 프레임·스캔 사진 가져오기 (LIMO 읽기 전용, id $RID)"
PHOTO=$($PY -I -c "
import json
try: r = json.load(open('$OUT/result.json')).get('result') or {}
except Exception: r = {}
print((r.get('cam_held') or {}).get('photo') or '')" 2>/dev/null)
if [ -n "$PHOTO" ] && fetch "$PHOTO" "$OUT/held.jpg"; then echo "쥠 확인 프레임: $PHOTO → $OUT/held.jpg"; else echo "(쥠 확인 프레임 없음: 집기 단계에서 끝났거나 카메라 확인을 안 한 경우. cam_held=${PHOTO:-없음})"; fi
fetch "${RID}_overview.jpg" "$OUT/overview.jpg" && echo "스캔 전체 사진 → $OUT/overview.jpg"
fetch "${RID}_ap_start.jpg" "$OUT/ap_start.jpg" && echo "접근 시작 사진 → $OUT/ap_start.jpg"

echo; echo "== B. 세 모델로 재기 (기존 1118 / 새 2차 / 1차)"
ARGS=()
for pair in "쥠확인=held.jpg" "스캔=overview.jpg" "접근시작=ap_start.jpg" "모델시작=00.jpg" "모델끝=end.jpg" "집은뒤=now.jpg"; do
    f=${pair#*=}; [ -f "$OUT/$f" ] && ARGS+=("${pair%%=*}=$OUT/$f")
done
[ ${#ARGS[@]} -eq 0 ] && { echo "!! 분석할 사진이 없음"; exit 1; }
(cd /tmp && $PY -I $HOME/limo_run/eval_held_frames.py --out "$OUT" "${ARGS[@]}" 2>&1 | grep -v -i "warn\|deprecat")
echo
echo "== 끝. 결과 폴더: $OUT   (비교 그림: $OUT/held_compare.jpg)"
echo "   - '>> 쥠 확인 프레임, 새2차' 줄이 이번 시험의 답: '쥠으로 인식' 이면 새 모델이 이 프레임의 쥔 접시를 알아본 것."
echo "   - LIMO 는 아직 기존 모델이라 실행기는 '빈손' 판정 → 접시가 떨어졌을 수 있음. 팔은 접힌 채 그리퍼가 열려 있어야 정상."
