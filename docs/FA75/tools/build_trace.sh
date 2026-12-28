set -eo pipefail
source env.sh v2.log
python3 trace.py >trace.log 2>&1
./final >final.csv 2>final_events.csv
./slow >slow.csv 2>slow_events.csv
bash frozen.sh sim_closed C >sim_closed.C.log 2>&1 & p=$!
bash frozen.sh fault C >fault.C.log 2>&1
wait "$p"
python3 summary.py >summary.log
