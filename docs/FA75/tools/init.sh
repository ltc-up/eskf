#!/usr/bin/env bash
set -eo pipefail
# Run in a fresh experiments subdirectory with the two workspace logs.
test -s v2.log && test -s verify.log
T=$HOME/flyagle/eskf_localizer/docs/FA75/tools
for k in sim_closed fault;do
 for ext in yaml in;do ln -s "../FA74/$k.$ext" .;done
done
cp "$T"/*.{cpp,py,sh} .
cp ../FA75/old_events.csv .
