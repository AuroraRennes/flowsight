#!/bin/sh
# Turns a capture of an A53 traced with branch broadcast into the compactor_tb files, as
# compactor_<name>.<config|frames|events>.hex in sim/data.
#   sim/data/compactor_capture.sh <capture directory> <name>
# The directory holds snapshot/cstrace.bin (16-byte formatted frames), decode.opencsd (its
# trc_pkt_lister listing) and range.txt (the traced range, low and high). The events come from
# `insight compact`; set INSIGHT to run another one, e.g. INSIGHT="uv run --project <dir> insight".
set -eu

capture=${1:?usage: compactor_capture.sh <capture directory> <name>}
name=${2:?usage: compactor_capture.sh <capture directory> <name>}
data=$(cd "$(dirname "$0")" && pwd)
prefix=$data/compactor_$name

read -r low high < "$capture/range.txt"

# low, high, then the load bias (low), one 64-bit word per line
printf '%016x\n%016x\n%016x\n' "$low" "$high" "$low" > "$prefix.config.hex"

# One frame per line, byte 0 in the low bits
python3 -I -c '
import sys
data = open(sys.argv[1], "rb").read()
if len(data) % 16:
    sys.exit("compactor_capture.sh: not a whole number of frames")
for i in range(0, len(data), 16):
    print(data[i:i + 16][::-1].hex())
' "$capture/snapshot/cstrace.bin" > "$prefix.frames.hex"

${INSIGHT:-insight} compact "$capture/decode.opencsd" --range "$low" "$high" --base "$low" \
    --hex -o "$prefix.events.hex"
