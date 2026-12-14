#!/bin/sh
# LIMO physical_ai_server 컨테이너 안에서 ACT 실행기를 켠다 (이미 켜져 있으면 그대로). 호스트에서:
#   docker exec -d physical_ai_server sh /workspace/ts_act/ts_act_up.sh
cd /workspace/ts_act || exit 1
if [ -f runner.pid ] && grep -q ts_act_runner "/proc/$(cat runner.pid)/cmdline" 2>/dev/null; then echo "이미 켜져 있음"; exit 0; fi
echo $$ > runner.pid
# 12/14 21시 리드: 접시 쥠 판정(손목 사진 흰 부분) 끔 = ACT_KEEP_CAM=0 (고무 패드 시험). 되돌리기: 호스트 ~/ts_backup/ts_act_up_before_nocam_1214.sh
# CUDA_VISIBLE_DEVICES= : GPU 를 아예 안 열게 (11/30 실물: 실행기가 GPU 를 잡고 있는 동안 손목 노드 scan 이 CUDA out of memory)
ACT_START_CHECK=0 ACT_KEEP_POSE=1 ACT_KEEP_CAM=0 ACT_PRELOAD=plate CUDA_VISIBLE_DEVICES= TORCH_HOME=/workspace/ts_act_models/torch HF_HUB_OFFLINE=1 PYTHONDONTWRITEBYTECODE=1 PYTHONUNBUFFERED=1 \
  exec /workspace/ts_act_venv/bin/python ts_act_runner.py > runner.log 2>&1
