set -eo pipefail
cd "${FA73_DIR:-/media/ltc/新加卷/autoeagle/eskf_data/experiments/FA73}"
find . -xtype f ! -name SHA256SUMS ! -name checksum.log ! -path '*/__pycache__/*' ! -name causal_observer -print0 | sort -z | xargs -0 sha256sum > SHA256SUMS
sha256sum -c SHA256SUMS >checksum.log
