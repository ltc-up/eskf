#!/usr/bin/env bash
set -euo pipefail
export OPENBLAS_NUM_THREADS=1
for case in sim_closed_base fault_base sim_closed_dropout sim_closed_noise_delay; do
 seed=${case%%_base}; seed=${seed%%_dropout}; seed=${seed%%_noise_delay}
 for timing in ideal arrival; do
  f=${case}_${timing}
  for arm in A B C D; do
   mode=finite; [[ "$arm" == B || "$arm" == D ]] && mode=projection
   if [[ "$arm" == A || "$arm" == B ]]; then
     ./core15 "${seed}_seed.txt" "$f.bin" "${f}_grid.bin" "${f}_$arm.csv" "$mode" >"${f}_$arm.log" 2>&1
   else
     python3 core6.py "${seed}_seed.npz" "$f.bin" "${f}_grid.bin" "${f}_$arm.csv" "$mode" >"${f}_$arm.log" 2>&1
   fi
  done
 done
done
for case in sim_closed fault; do
 f=${case}_base_arrival
 ./core15 "${case}_seed.txt" "$f.bin" "${f}_grid.bin" "${f}_native.csv" native >"${f}_native.log" 2>&1
done
for ab in no_vy no_tilt; do
 f=sim_closed_base_arrival
 python3 core6.py sim_closed_seed.npz "$f.bin" "${f}_grid.bin" "${f}_D_${ab}.csv" projection "$ab" >"${f}_D_${ab}.log" 2>&1
done
python3 test_replay.py >test_replay.log 2>&1
python3 score.py --export >score.log 2>&1
