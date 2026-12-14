#!/bin/sh
# Copies the back end's hand cases from their build directory into sim/data, as
# backend_<case>.<name>.hex, and lists them in backend_cases.txt.
#   sim/data/backend_cases.sh [--check] <build directory>
# With --check, copies nothing and reports the files that differ.
set -eu

check=0
if [ "${1:-}" = --check ]; then
    check=1
    shift
fi
build=${1:?usage: backend_cases.sh [--check] <build directory>}
data=$(cd "$(dirname "$0")" && pwd)
names="bconfig records annot bitems values syscalls replies status regs checkpoints shadow"

list=$(mktemp)
trap 'rm -f "$list"' EXIT
for config in "$build"/*.bconfig.hex; do
    case=$(basename "$config" .bconfig.hex)
    echo "backend_$case" >> "$list"
done
[ -s "$list" ] || { echo "backend_cases.sh: no case in $build" >&2; exit 1; }

differ=0
compare() {  # compare <source> <copy>
    if ! cmp -s "$1" "$2"; then
        echo "differs: $2"
        differ=1
    fi
}

while read -r prefix; do
    case=${prefix#backend_}
    for name in $names; do
        if [ $check = 1 ]; then
            compare "$build/$case.$name.hex" "$data/$prefix.$name.hex"
        else
            cp "$build/$case.$name.hex" "$data/$prefix.$name.hex"
        fi
    done
done < "$list"

if [ $check = 1 ]; then
    compare "$list" "$data/backend_cases.txt"
    for file in "$data"/backend_*.hex; do
        [ -e "$file" ] || continue
        prefix=$(basename "$file" | cut -d. -f1)
        grep -qx "$prefix" "$list" || { echo "no longer a case: $file"; differ=1; }
    done
    exit $differ
fi
cp "$list" "$data/backend_cases.txt"
