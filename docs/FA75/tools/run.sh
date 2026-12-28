set -e
bash build_trace.sh
bash evaluate.sh >evaluate.log 2>&1 & p=$!
bash closed.sh >closed.log 2>&1 & q=$!
wait "$p"
wait "$q"
