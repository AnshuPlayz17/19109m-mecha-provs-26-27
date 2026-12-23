#!/bin/sh
# Tests mlib on this computer (no robot). Needs g++ or clang++.
cd "$(dirname "$0")" || exit 1
out="$(mktemp -d)"
trap 'rm -rf "$out"' EXIT
${CXX:-g++} -std=c++20 -O1 -Wall -Wextra -fsanitize=address,undefined -o "$out/mlib_test" mlib_test.cpp && "$out/mlib_test" || exit 1
# and every planned run on a simulated robot (one at a time: g++ -std=c++20 -O2 -DRUN=A1 skills_sim.cpp -o sim && ./sim v, v = every step)
RUNS="A1 A2 A5 L1 L2 L3 L4 B1 B2 B3 B4 183 188"
n=0
for run in $RUNS; do
	(${CXX:-g++} -std=c++20 -O2 -Wall -Wextra -DRUN=$run -o "$out/sim$run" skills_sim.cpp && "$out/sim$run" > "$out/$run.txt" && : > "$out/$run.ok") &
	n=$((n + 1)); [ $((n % 4)) = 0 ] && wait # four at a time
done
wait
bad=0
for run in $RUNS; do
	cat "$out/$run.txt"
	[ -f "$out/$run.ok" ] || bad=1
done
exit $bad
