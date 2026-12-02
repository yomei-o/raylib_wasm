# raylib_wasm

[raylib](https://github.com/raysan5/raylib) を Emscripten で WebAssembly にビルドしたデモ。
**WebGL があってもなくても動く**ように、2 種類のバイナリを用意して実行時に自動で切り替えます。

デモ: https://yomei-o.github.io/raylib_wasm/

| ファイル | レンダラ | 描画先 |
|---|---|---|
| `docs/raylib_gl.{js,wasm}` | `GRAPHICS_API_OPENGL_ES2` | WebGL 1.0 |
| `docs/raylib_sw.{js,wasm}` | `GRAPHICS_API_OPENGL_SOFTWARE` (rlsw) | Canvas 2D (`putImageData`) |

`docs/index.html` は判定用のキャンバスで `getContext('webgl')` を試し、使えれば WebGL 版、使えなければソフトウェア版を読み込みます。
URL に `?renderer=gl` / `?renderer=sw` を付けると手動で切り替えられます。

## デモ内容

- 回転する 3D キューブ + グリッド
- 重力で跳ねるボール（クリック / タッチ押しっぱなしで追加、右クリック / スペースでリセット）
- 使用中のレンダラ名・FPS を表示

## ビルド

```sh
git clone --recursive https://github.com/yomei-o/raylib_wasm.git
cd raylib_wasm
sh build.sh            # emsdk の場所は EMSDK=/path/to/emsdk で指定（既定 /c/prog/emsdk/emsdk）
cd docs && python -m http.server 8000   # http://localhost:8000/
```

raylib は `raylib/` にサブモジュールとして入っています。Make/CMake は使わず、`build.sh` で `rcore rshapes rtextures rtext rmodels raudio` を直接 `emcc` してから静的ライブラリにまとめています。

### ハマりどころ（build.sh で対処済み）

- **Windows で rlsw.h が見つからない**: rlsw.h は `#include __FILE__` で自分自身を再読込するが、Windows の clang は `__FILE__` を `raylib/src\external/rlsw.h` のようにバックスラッシュ混じりで作るため失敗する。`raylib/src` 内で相対パスでコンパイルし、`-fmacro-prefix-map=.\=./ -I.` でパスを正規化している。
- **ソフトウェア版で赤と青が逆になる**: rlsw の既定出力は BGRA だが、Canvas の `ImageData` は RGBA。`-DRLSW_FRAMEBUFFER_OUTPUT_BGRA=false` を付ける。
- デモ側（`demo/main.c`）は `GRAPHICS_API_*` を定義しない。レンダラ種別は実行時に `rlGetVersion()` で判別する。
