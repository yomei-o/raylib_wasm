#!/bin/sh
# 検証用: raylib を PLATFORM_MEMORY + ソフトウェア描画で WASM にし、city.c を Node で動かす
#   sh tools/build_node.sh SIMTEST   → node build/city_SIMTEST.js（描画なしで 20 分走らせて事故を数える）
#   sh tools/build_node.sh BENCH     → node build/city_BENCH.js（カメラごとの描画時間）
# リポジトリのルートで node を実行する（assets/ を相対パスで読む）
set -e
cd "$(dirname "$0")/.."
ROOT="$(pwd)"
MODE=${1:-SIMTEST}
EMSDK="${EMSDK:-/c/prog/emsdk/emsdk}"
EMDIR="$EMSDK/upstream/emscripten"
EXE=""; [ -x "$EMDIR/emcc.exe" ] && EXE=".exe"
EMCC="$EMDIR/emcc$EXE"; EMAR="$EMDIR/emar$EXE"
SRC=raylib/src
lib=build/libraylib_mem.a
if [ ! -f "$lib" ]; then
  mkdir -p build/mem; objs=""
  for m in rcore rshapes rtextures rtext rmodels raudio; do
    (cd "$SRC" && "$EMCC" -c "$m.c" -o "$ROOT/build/mem/$m.o" -O3 -msimd128 -msse4.1 -std=gnu99 \
      -Wno-missing-braces -Wno-typedef-redefinition -I. "-fmacro-prefix-map=.\=./" \
      -DPLATFORM_MEMORY -DGRAPHICS_API_OPENGL_SOFTWARE -DRLSW_FRAMEBUFFER_OUTPUT_BGRA=false)
    objs="$objs build/mem/$m.o"
  done
  "$EMAR" rcs "$lib" $objs
fi
"$EMCC" demo/city.c "$lib" -o "build/city_$MODE.js" -O2 -I"$SRC" -D"$MODE" \
  -s NODERAWFS=1 -s ALLOW_MEMORY_GROWTH=1 -s STACK_SIZE=4194304 -s EXIT_RUNTIME=1
echo "built build/city_$MODE.js"
