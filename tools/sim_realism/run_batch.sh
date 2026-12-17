#!/usr/bin/env bash
# 시뮬 전용: ①면 → 안 닿음 → ②면 도킹 판을 seed·반사배율·(고침 전/후) 로 돌림. run_batch.sh 접두어 "seeds" "scales" "robust들"
D=$HOME/limo_sim_find; P=$1; for sd in $2; do for sc in $3; do for rb in $4; do
  N=${P}_s${sd}_r${sc}_b${rb}; REACH=1 OBJ_REL=cup:0:0.13 SIM_SEED=$sd SIM_REFL_SCALE=$sc TS_CHECK_ROBUST=$rb bash $D/run_degrade.sh $N > $D/results/$N.out 2>&1
  python3 $D/analyze_check.py $N | tee -a $D/results/${P}_table.txt
done; done; done
echo BATCH_DONE >> $D/results/${P}_table.txt
