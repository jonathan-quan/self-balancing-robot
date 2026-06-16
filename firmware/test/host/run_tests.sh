#!/usr/bin/env sh
# Builds and runs the control-core host tests with the native C compiler.
# No ESP-IDF needed. Usage (from anywhere):  sh firmware/test/host/run_tests.sh
set -eu
here=$(cd "$(dirname "$0")" && pwd)
fw=$(cd "$here/../.." && pwd)
mkdir -p "$here/build"
${CC:-gcc} -std=c11 -O1 -g -Wall -Wextra -Werror ${CFLAGS:-} \
    -I "$fw/components/bb_core/include" -I "$fw/main" -I "$here" \
    "$fw"/components/bb_core/src/*.c "$here/plant.c" "$here/test_main.c" \
    -lm -o "$here/build/bb_host_tests"
"$here/build/bb_host_tests"
