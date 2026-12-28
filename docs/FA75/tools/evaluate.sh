set -e
export D=$PWD
source env.sh v2.log
T=$HOME/flyagle/eskf_localizer/docs/FA75/tools
for k in sim_closed fault;do
 (python3 "$T/clone.py" "$k" && python3 "$T/extract.py" "$k") >"$k.clone.log" 2>&1 &
 pids+=("$!")
done
for p in "${pids[@]}";do wait "$p";done
for s in score covariance events recovery;do python3 "$T/$s.py" >"$s.log" 2>&1;done
