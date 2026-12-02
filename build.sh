#!/bin/sh
# raylib を WASM で 2 種類ビルドする
#   docs/raylib_gl.{js,wasm} : WebGL (GLES2)
#   docs/raylib_sw.{js,wasm} : ソフトウェアレンダラ (rlsw → Canvas2D, WebGL 不要)
# docs/index.html が WebGL の有無を判定して自動で切り替える。EMSDK で emsdk の場所を変えられる
set -e
cd "$(dirname "$0")"
ROOT="$(pwd)"
EMSDK="${EMSDK:-/c/prog/emsdk/emsdk}"
EMCC="$EMSDK/upstream/emscripten/emcc.exe"
[ -x "$EMCC" ] || EMCC="$EMSDK/upstream/emscripten/emcc"
EMAR="$EMSDK/upstream/emscripten/emar.exe"
[ -x "$EMAR" ] || EMAR="$EMSDK/upstream/emscripten/emar"

SRC=raylib/src
MODS="rcore rshapes rtextures rtext rmodels raudio"
mkdir -p build docs

build_variant() { # $1=名前 $2=GRAPHICS マクロ
  name=$1; gfx=$2
  objdir="$ROOT/build/$name"; mkdir -p "$objdir"
  objs=""
  for m in $MODS; do
    # raylib/src 内で相対パスのままコンパイルする（rlsw.h の `#include __FILE__` が
    # Windows ではバックスラッシュ入りのパスになって見つからなくなるため）
    (cd "$SRC" && "$EMCC" -c "$m.c" -o "$objdir/$m.o" -Os -std=gnu99 \
      -Wno-missing-braces -Wno-typedef-redefinition -I. "-fmacro-prefix-map=.\=./" -DPLATFORM_WEB -D"$gfx" \
      -DRLSW_FRAMEBUFFER_OUTPUT_BGRA=false)  # Canvas2D の ImageData は RGBA 順
    objs="$objs $objdir/$m.o"
  done
  rm -f "build/libraylib_$name.a"
  "$EMAR" rcs "build/libraylib_$name.a" $objs
  # デモ側は GRAPHICS マクロ不要（レンダラは実行時に rlGetVersion() で判別）
  "$EMCC" demo/main.c "build/libraylib_$name.a" -o "docs/raylib_$name.js" -Os -I"$SRC" \
    -s USE_GLFW=3 -s ALLOW_MEMORY_GROWTH=1 \
    -s MODULARIZE=1 -s EXPORT_NAME=createRaylib
  echo "built docs/raylib_$name.js"
}

build_variant gl GRAPHICS_API_OPENGL_ES2
build_variant sw GRAPHICS_API_OPENGL_SOFTWARE
