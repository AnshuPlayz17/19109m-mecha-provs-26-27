#!/bin/sh
# Tests mlib on this computer (no robot). Needs g++ or clang++.
cd "$(dirname "$0")" || exit 1
out="$(mktemp -d)"
trap 'rm -rf "$out"' EXIT
${CXX:-g++} -std=c++20 -O1 -Wall -Wextra -fsanitize=address,undefined -o "$out/mlib_test" mlib_test.cpp && "$out/mlib_test" || exit 1
# and the whole 183 and 188 skills runs on a simulated robot (add the letter v at the end of a sim line for every step)
for run in 183 188; do
	(${CXX:-g++} -std=c++20 -O2 -Wall -Wextra -DRUN=$run -o "$out/sim$run" skills_sim.cpp && "$out/sim$run" > "$out/$run.txt"; echo $? > "$out/$run.ok") &
done
wait
cat "$out/183.txt" "$out/188.txt"
[ "$(cat "$out/183.ok" "$out/188.ok" | tr -d '\n')" = 00 ]
