#!/usr/bin/env bash
# Zig 0.14.1 includes the Clang WebAssembly target and wasm-ld.
set -euo pipefail
cd "$(dirname "$0")/.."
zig c++ -target wasm32-freestanding -std=c++20 -O3 -msimd128 -mbulk-memory \
    -Wall -Wextra -Wglobal-constructors -Werror -fno-exceptions -fno-rtti -nostdlib -ffp-contract=off \
    -Wl,--no-entry -Wl,--export-dynamic -Wl,--import-symbols -Wl,--strip-all \
    -Wl,-z,stack-size=262144 engine/*.cpp -o lib/skier.wasm
chmod 644 lib/skier.wasm
