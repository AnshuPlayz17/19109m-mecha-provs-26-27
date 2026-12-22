#!/bin/sh
# Tests mlib on this computer (no robot). Needs g++ or clang++.
cd "$(dirname "$0")" || exit 1
out="$(mktemp -d)"
trap 'rm -rf "$out"' EXIT
${CXX:-g++} -std=c++20 -O1 -Wall -Wextra -fsanitize=address,undefined -o "$out/mlib_test" mlib_test.cpp && "$out/mlib_test"
