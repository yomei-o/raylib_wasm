# raylib_wasm

[raylib](https://github.com/raysan5/raylib) を Emscripten で WebAssembly にビルドしたデモ集。
**WebGL があってもなくても動く**ように、各デモを 2 種類のバイナリにして実行時に自動で切り替えます。

- ボールのデモ: https://yomei-o.github.io/raylib_wasm/
- 自動運転の街のデモ: https://yomei-o.github.io/raylib_wasm/city.html

| ファイル | レンダラ | 描画先 |
|---|---|---|
| `docs/<app>_gl.{js,wasm}` | `GRAPHICS_API_OPENGL_ES2` | WebGL 1.0 |
| `docs/<app>_sw.{js,wasm}` | `GRAPHICS_API_OPENGL_SOFTWARE` (rlsw) | Canvas 2D (`putImageData`) |

`docs/loader.js` は判定用のキャンバスで `getContext('webgl')` を試し、使えれば WebGL 版、使えなければソフトウェア版を読み込みます。
URL に `?renderer=gl` / `?renderer=sw` を付けると手動で切り替えられます。

## 自動運転の街 (`demo/city.c`)

碁盤目の街を車が走り回り、1 台（自車 / ego）を自動運転車として可視化します。

- **街**: [Kenney](https://kenney.nl) の City Kit (Roads / Commercial / Suburban) と Car Kit の 3D モデル（CC0）。中心部はビル、外側は住宅地
- **交通**: 左側通行、交差点ごとの信号サイクル（青 8 秒・黄 2 秒・全赤 1 秒）、IDM による追従走行、黄信号での停止/通過判断、右折車は対向の直進・左折車に譲る、交差点内で止まらない（先が詰まっていたら進入しない）、詰まったまま 3 秒たったら経路を引き直す
- **歩行者**: Kenney Mini Characters（CC0、歩きアニメーション付き）。交差点の四隅を結ぶ歩道と横断歩道を歩き回る。横断歩道は歩行者用信号（平行する車の信号が青で、黄・全赤までに渡り切れるときだけ渡り始める）に従い、車が横断歩道の上にいる・曲がって入ってくる最中なら待つ。曲がる車は横断歩道を渡っている／渡ろうとしている歩行者に譲る（停止線か交差点内で待つ）
- **路上駐車**: ブロックの中ほどに止まっている車（既定 8 台。1 つの交差点につながる道路のうち 1 本まで）。後ろから来た車は対向車線が空いていれば中央へ寄せて追い越し、空いていなければ後ろで待つ（WAIT (PARKED CAR)）。追い越し中の車がいる間は、対向車はその手前で待ち、交差点からその車線へ入る車は停止線で待つ。駐車車両の先に車がいるときや車道に人がいるときは追い越しを始めない
- **横断歩道のないところを渡る歩行者**: 歩道を歩き始めるときに 25% の確率で、ブロックの途中で道路を渡る。歩道の縁で左右を見て、4 秒以内に来る車がいなければ渡り始める。車は車道の上の歩行者の手前で止まる（自分の通る線へ近づいている人・線の上の人）
- **駐車場と自車の行き先**: 街に 4 か所の駐車場（P1〜P4、道路の左側＝左折だけで出入りできる側）。自車は駐車場に止まった状態から始まり、別の駐車場を行き先に選んで、後退で通路へ出る → 車線の隙間と歩道の人を確かめて合流 → 最短経路（右折は少し遠回り扱い）で走る → 入口の手前で減速し、歩道に人がいなければ頭から入れて駐車 → 4 秒後に次の駐車場へ、を繰り返す。経路の帯は駐車場の中まで描き、行き先のスペースを緑で示す
- **自車の表示**: 予定経路（緑の帯）、周辺車両の検知枠（赤=先行車 / 黄=近い / 水色=検知範囲内）、歩行者の検知枠（橙）、距離と速度のラベル、次の信号、速度・状態（CRUISE / FOLLOW / STOP (RED) / YIELD (PEDESTRIAN) …）
- **信号機** は Kenney のキットにないので、柱と横型の灯器（左から 青・黄・赤）を手続き的に描画
- **カメラ**: CHASE（自車の後ろ）/ ORBIT（ドラッグで回転・ホイールで拡大縮小）/ TOP（自車の真上）/ FRONT（自車の前方カメラ視点）。画面右上のボタンか 1/2/3/4・C キー。スペースで一時停止
- **前方カメラ**: 自車のフロントガラス上部（高さ約 1.4 m、水平画角 90°、35mm 換算 約 18mm）から見た映像を右上にワイプ表示（クリックで FRONT 全画面）。経路や検知枠を重ねない生画像で、VLA の入力画像に相当する

URL パラメータ: `?parked=N`（路上駐車、既定 8、最大 12）、`?jay=N`（横断歩道のないところを渡る確率 %、既定 25）、`?cam=0|1|2|3`、`?fcam=N`（前方カメラの横の解像度、既定 320、0 でワイプなし）、`?fov=N`（前方カメラの水平画角、既定 90、30〜150）、`?cars=N`（台数、既定 44、最大 96）、`?peds=N`（歩行者、既定 48、最大 120）、`?seed=N`（街と車の配置）、`?lod=0|1`

### VLA 用の JS API（city.html）

```js
getFrontCamera()  // 前方カメラ画像を ImageData (RGBA, 320x180) で返す（呼んだ瞬間の状態を描く）
getEgoState()     // {t, speed_kmh, state, lead_gap_m, signal, signal_dist_m, x_m, z_m, heading_deg, in_intersection,
                  //  mode (road|parked|leaving_lot|entering_lot), from_lot, goal_lot, goal_dist_m, arrivals}
setPaused(true)   // 推論中はシミュレーションを止める → setPaused(false) で再開
```

ページ下の「前方カメラ画像を保存」で PNG を保存できます。中身は wasm 側の `vla_capture()` / `vla_width()` / `vla_height()` / `vla_state()` / `vla_pause()`（`window.raylib._vla_capture()` などで直接も呼べる）。

### ソフトウェア描画の高速化

rlsw は CPU で描くので三角形数がそのまま速度に効きます（解像度はほとんど効かない）。ソフトウェア版では次を入れて、1 フレーム 80〜160ms → 約 31ms（WASM、Node で計測）にしています。

- 視錐台カリング（全レンダラ共通）
- 遠景の LOD: 家は「壁の箱 + 切妻屋根」、ビルは「箱 + 階ごとの窓の帯」、車は「車体 + 8 角柱タイヤ」→ さらに遠くは「箱 2 つ」。色は読み込み時にモデルの三角形を走査して、壁（垂直面）と屋根（上向き面）のテクスチャ平均色を面積で重み付けして求める
- raylib を `-O3 -msimd128 -msse4.1` でビルド（rlsw の SSE4.1 経路が WASM SIMD に変換される）
- 住宅地の家を 6 割程度にして残りは庭木
- 歩行者は遠くでは箱（服の平均色の胴 + 頭）。アニメーションは骨格が共通なので 1 体分だけ読み込み、ほかのモデルからは `tools/strip_anims.py` で削ってある

### 検証用のビルド（Node）

`demo/city.c` は `-DSIMTEST`（描画なしで 20 分走らせて、車どうしの重なり・車体の矩形の重なり・駐車車両との接触・車と歩行者の接触・停滞時間・自車の到着回数を数える）と `-DBENCH`（カメラごとの描画時間と画面の PNG）でもビルドできます。raylib を `PLATFORM_MEMORY` + `GRAPHICS_API_OPENGL_SOFTWARE` で WASM にして Node で動かします。

```sh
sh tools/build_node.sh SIMTEST && SEED=7 node build/city_SIMTEST.js   # URL パラメータは環境変数で（CARS=, PARKED=, JAY=, SEED= …）
sh tools/build_node.sh BENCH && SIMT=100 node build/city_BENCH.js     # 100 秒走らせてから build/bench_*.png
```

20 分（seed 7 / 3 / 11 / 5 の 4 通り）: 車体の重なり 0〜1 回、駐車車両との接触 0、車と歩行者の接触 0、路上駐車の追い越し 490〜510 回、ブロックの途中の横断 420〜440 回、自車の駐車場への到着 15〜18 回。

車は道路に対して小さめ（`CAR_SCALE` 0.16、幅 0.24 タイル ≒ 2.1 m、車線は 0.4 タイル ≒ 3.5 m）。最初は 0.2（幅が車線の 75%）だったが、追い越しで対向車線へ大きくはみ出し、曲がるときに車体が歩道の角にかかっていたので小さくした。路上駐車は歩道側へ寄せて止まり、追い越す車は中央へ 0.11 寄せるだけで対向車とすれ違える。

## ボール (`demo/balls.c`)

回転する 3D キューブ + 重力で跳ねるボール（クリック / タッチ押しっぱなしで追加、右クリック / スペースでリセット）。

## ビルド

```sh
git clone --recursive https://github.com/yomei-o/raylib_wasm.git
cd raylib_wasm
sh build.sh            # emsdk の場所は EMSDK=/path/to/emsdk で指定（既定 /c/prog/emsdk/emsdk）
cd docs && python -m http.server 8000   # http://localhost:8000/
```

raylib は `raylib/` にサブモジュールとして入っています。Make/CMake は使わず、`build.sh` で `rcore rshapes rtextures rtext rmodels raudio` を直接 `emcc` してから静的ライブラリにまとめています（作り直すときは `build/` を消す）。
3D モデル（`assets/`）は `file_packager` で `docs/assets.data` にまとめ、WebGL 版・ソフトウェア版の両方が `--pre-js` で同じファイルを読みます。

### ハマりどころ（build.sh で対処済み）

- **Windows で rlsw.h が見つからない**: rlsw.h は `#include __FILE__` で自分自身を再読込するが、Windows の clang は `__FILE__` を `raylib/src\external/rlsw.h` のようにバックスラッシュ混じりで作るため失敗する。`raylib/src` 内で相対パスでコンパイルし、`-fmacro-prefix-map=.\=./ -I.` でパスを正規化している。
- **ソフトウェア版で赤と青が逆になる**: rlsw の既定出力は BGRA だが、Canvas の `ImageData` は RGBA。`-DRLSW_FRAMEBUFFER_OUTPUT_BGRA=false` を付ける。
- デモ側は `GRAPHICS_API_*` を定義しない。レンダラ種別は実行時に `rlGetVersion()` で判別する。

## ライセンス

- 3D モデル: Kenney (www.kenney.nl) — CC0。各キットの `License.txt` を `assets/*/` に同梱
