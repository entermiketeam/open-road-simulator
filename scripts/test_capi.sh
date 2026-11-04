#!/usr/bin/env bash
# Builds the shared library and runs the pure-C smoke test against it.
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
"$ROOT/scripts/build_lib.sh" >/dev/null
case "$(uname)" in
  Darwin) PLAT=Mac; LIB=libopenroad.dylib ;;
  *)      PLAT=Linux; LIB=libopenroad.so ;;
esac
OUT="$ROOT/build/$PLAT"
cc -std=c99 -Wall -Wextra -O2 -I"$OUT" "$ROOT/sim/capi/smoketest/smoke.c" -L"$OUT" -lopenroad -lm \
   -Wl,-rpath,"$OUT" -o "$OUT/smoke"
"$OUT/smoke"
