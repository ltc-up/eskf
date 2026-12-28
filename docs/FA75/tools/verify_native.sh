set -eo pipefail
source env.sh v2.log
python3 stress.py > stress.log 2>&1
for arm in REF DIR; do
 bash canonical.sh sim_closed "$arm" >sim_closed.$arm.log 2>&1 & pid=$!
 bash canonical.sh fault "$arm" >fault.$arm.log 2>&1
 wait "$pid"
done
python3 canonical_check.py
