#!/bin/sh
# raylib を WASM で 2 種類ビルドし、デモをリンクする
#   docs/<app>_gl.{js,wasm} : WebGL (GLES2)
#   docs/<app>_sw.{js,wasm} : ソフトウェアレンダラ (rlsw → Canvas2D, WebGL 不要)
#   docs/assets.data        : 3D モデル（両方の版で共有）
# docs/loader.js が WebGL の有無を判定して自動で切り替える。EMSDK で emsdk の場所を変えられる
# raylib を作り直すときは build/ を消す
set -e
cd "$(dirname "$0")"
ROOT="$(pwd)"
EMSDK="${EMSDK:-/c/prog/emsdk/emsdk}"
EMDIR="$EMSDK/upstream/emscripten"
EXE=""; [ -x "$EMDIR/emcc.exe" ] && EXE=".exe"
EMCC="$EMDIR/emcc$EXE"
EMAR="$EMDIR/emar$EXE"
PACKER="$EMDIR/tools/file_packager$EXE"

SRC=raylib/src
MODS="rcore rshapes rtextures rtext rmodels raudio"
mkdir -p build docs

build_lib() { # $1=名前 $2=GRAPHICS マクロ $3=最適化フラグ
  name=$1; gfx=$2; opt=$3
  lib="build/libraylib_$name.a"
  [ -f "$lib" ] && return 0
  objdir="$ROOT/build/$name"; mkdir -p "$objdir"
  objs=""
  for m in $MODS; do
    # raylib/src 内で相対パスのままコンパイルする（rlsw.h の `#include __FILE__` が
    # Windows ではバックスラッシュ入りのパスになって見つからなくなるため）
    (cd "$SRC" && "$EMCC" -c "$m.c" -o "$objdir/$m.o" $opt -std=gnu99 \
      -Wno-missing-braces -Wno-typedef-redefinition -I. "-fmacro-prefix-map=.\=./" -DPLATFORM_WEB -D"$gfx" \
      -DRLSW_FRAMEBUFFER_OUTPUT_BGRA=false)  # Canvas2D の ImageData は RGBA 順
    objs="$objs $objdir/$m.o"
  done
  "$EMAR" rcs "$lib" $objs
  echo "built $lib"
}

# 3D モデルを 1 つのデータファイルにまとめる（gl/sw 両方の版が --pre-js で同じものを読む）
(cd docs && "$PACKER" assets.data --preload "$ROOT/assets@/assets" --exclude '*.txt' \
  --js-output="$ROOT/build/assets_loader.js" > /dev/null)
echo "built docs/assets.data"

# $1=アプリ名(demo/<app>.c) $2=variant $3=追加フラグ
build_app() {
  app=$1; name=$2; shift 2
  # デモ側は GRAPHICS マクロ不要（レンダラは実行時に rlGetVersion() で判別）
  "$EMCC" "demo/$app.c" "build/libraylib_$name.a" -o "docs/${app}_$name.js" -Os -I"$SRC" \
    -s USE_GLFW=3 -s ALLOW_MEMORY_GROWTH=1 -s STACK_SIZE=1048576 \
    -s MODULARIZE=1 -s EXPORT_NAME=createRaylib "$@"
  echo "built docs/${app}_$name.js"
}

for v in gl sw; do
  # ソフトウェア版は CPU で描くので -O3 + WASM SIMD（rlsw の SSE4.1 経路が wasm simd128 に変換される）
  if [ $v = gl ]; then build_lib gl GRAPHICS_API_OPENGL_ES2 "-Os"
  else build_lib sw GRAPHICS_API_OPENGL_SOFTWARE "-O3 -msimd128 -msse4.1"; fi
  build_app balls $v
  build_app city $v -O3 -s FORCE_FILESYSTEM=1 --pre-js build/assets_loader.js \
    -s EXPORTED_RUNTIME_METHODS=HEAPU8,UTF8ToString
done

# キャッシュ対策: loader.js がこの ID を js/wasm/data の URL に付ける
date +%Y%m%d%H%M%S > docs/build_id.txt
