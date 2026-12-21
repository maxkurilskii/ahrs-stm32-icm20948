#!/bin/bash

set -e

PROJECT_DIR="$(cd "$(dirname "$0")" && pwd)"

cmake -B "$PROJECT_DIR/build" \
      -S "$PROJECT_DIR" \
      -DCMAKE_TOOLCHAIN_FILE="$PROJECT_DIR/cmake/arm-gcc-toolchain.cmake" \
      -DCMAKE_BUILD_TYPE=Debug

cmake --build "$PROJECT_DIR/build" -j4
