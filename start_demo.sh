#!/usr/bin/env bash
set -eu
cd -- "$(dirname -- "$0")"
mkdir -p build
(
  cd build
  cmake -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON ..
  cmake --build . -- -j2
  ctest --output-on-failure
)
if [ "${1:-}" = "--test" ]; then exec ./build/optics_tests; fi
exec ./build/LightRoom "$@"
