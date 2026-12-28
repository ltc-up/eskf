set -eo pipefail
source env.sh v2.log
T=$HOME/flyagle/eskf_localizer/docs/FA75/tools
export MPLBACKEND=Agg PYTHONPATH="$T:$PYTHONPATH"
python3 "$T/plots.py"
python3 "$T/diagnose.py"
python3 counterexample.py
python3 closed_eval.py
python3 "$T/closed_plot.py"
python3 "$T/unified.py"
python3 compare_visual.py
python3 "$T/validate.py"
