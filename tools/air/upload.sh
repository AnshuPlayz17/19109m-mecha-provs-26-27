#!/bin/sh
# Build and upload over Wi-Fi: sh tools/air/upload.sh   (add --after run to start the program right away)
set -e
cd "$(dirname "$0")/../.."
. tools/air/connect.sh
pros make
for f in bin/hot.package.bin bin/cold.package.bin; do [ -f "$f" ] || { echo "$f is missing: the build didn't work"; exit 1; }; done
# one connection: send the program, then the Pi uploads it over the USB cable
tar cz project.pros bin/hot.package.bin bin/cold.package.bin |
	robot "$ROBOT" "set -e; mkdir -p air/program; tar xz -C air/program; cd air/program; ../venv/bin/pros upload $*"
