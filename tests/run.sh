#!/bin/sh
# Tests mlib on this computer (no robot). Needs g++ or clang++.
cd "$(dirname "$0")" || exit 1
out="$(mktemp -d)"
trap 'rm -rf "$out"' EXIT
${CXX:-g++} -std=c++20 -O1 -Wall -Wextra -fsanitize=address,undefined -o "$out/mlib_test" mlib_test.cpp && "$out/mlib_test" || exit 1
# and the whole 188 skills run on a simulated robot (add the letter v at the end for every step)
${CXX:-g++} -std=c++20 -O2 -Wall -Wextra -o "$out/sim" skills188_sim.cpp && "$out/sim"
