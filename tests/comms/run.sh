#!/usr/bin/env sh
# Build and run the main_comms.h harness: natively on Linux, in a Linux container elsewhere (the same as tests/fdcan).
# Usage: run.sh <opendbc include path>
set -e
PANDA_DIR=$(cd "$(dirname "$0")/../.." && pwd)
OPENDBC_ROOT=${1:?opendbc include path}
BUILD='gcc -std=gnu11 -fno-builtin -Wall -Werror -Wno-pointer-to-int-cast -Wno-int-to-pointer-cast -Wno-unused-function \
  -I . -I board -I tests/fdcan/stub -I board/stm32h7/inc -I "$OPENDBC" tests/comms/harness.c -o /tmp/comms_harness && /tmp/comms_harness'
if [ "$(uname -s)" = "Linux" ]; then
  cd "$PANDA_DIR" && OPENDBC="$OPENDBC_ROOT" sh -c "$BUILD"
else
  docker run --rm -v "$PANDA_DIR:/panda:ro" -v "$OPENDBC_ROOT:/opendbc:ro" -e OPENDBC=/opendbc alpine:3.21 \
    sh -c "apk add -q gcc musl-dev >/dev/null && cd /panda && $BUILD"
fi
