# スキニング（Skinning）のサンプル

![スキニング（Skinning）](docs/skinning-eyecatch.png)

ボーンの動きに合わせてメッシュを変形させるスキニングの仕組みを、3Dの動きと数値で確認できるC++のサンプルプログラムです。4本のボーンを持つ腕のメッシュを、OpenGLの頂点シェーダーで変形させています。

解説記事: [ゲームプログラミングにおけるスキニング（Skinning）とは？](https://massie0414.com/index.php/game_production/game-programming/17127/)

実行中の動画: [docs/skinning-sample-demo.mp4](docs/skinning-sample-demo.mp4)（48秒、音声なし）

## 必要な環境

- Windows 10 / 11 (x64)
- Visual Studio 2026（「C++ によるデスクトップ開発」ワークロード、ツールセット v145）
- OpenGL 3.3以降に対応したグラフィックスドライバー

描画にはWindows標準のWin32 API・OpenGL・GDI+を使っているため、外部ライブラリは不要です。

## 実行方法

1. `SkinningSample.sln` をVisual Studio 2026で開く
2. F5キーで実行する

## 操作

| 操作 | 動作 |
|---|---|
| 1 | ボーンとメッシュ |
| 2 | スキンウェイト |
| 3 | Linear Blend Skinning（LBS） |
| 4 | Bind Poseと逆バインド行列 |
| C | 条件の切り替え（下の表） |
| ← → | 少しずつ戻す / 進める（一時停止します） |
| 3D表示をドラッグ | 視点を回転 |
| Space | 一時停止 / 再開 |
| R | 表示中のモードを最初から |
| Esc | 終了 |

| モード | Cキーで切り替わる条件 |
|---|---|
| 1 | スキニングをする / しない |
| 2 | ウェイトをなめらかに変える / 関節を境に切り替える |
| 3 | 肘を曲げる / ひねる |
| 4 | 逆バインド行列を使う / 使わない |

メッシュの色は、各ボーンの色をウェイトの割合で混ぜたものです。

## 1. ボーンとメッシュ

| スキニングをする | スキニングをしない |
|---|---|
| ![スキニングをした画面](docs/screenshot-follow.png) | ![スキニングをしない画面](docs/screenshot-follow-off.png) |

ボーンはShoulder → UpperArm → ForeArm → Handの階層構造で、親の行列に子の行列を順に掛けて全体での姿勢を求めます。スキニングをしないとボーンだけが動き、メッシュは取り残されます。

## 2. スキンウェイト

| なめらかに変える | 関節を境に切り替える |
|---|---|
| ![なめらかなウェイトの画面](docs/screenshot-weights.png) | ![境界で切り替わるウェイトの画面](docs/screenshot-weights-rigid.png) |

頂点A～Eのウェイトは、解説記事の例と同じ0.9 / 0.1から0.1 / 0.9までの値です。1本のボーンだけに割り当てると、肘の境界が折れたように見えます。

## 3. Linear Blend Skinning

| 90度曲げる | 150度ひねる |
|---|---|
| ![肘を曲げた画面](docs/screenshot-blend.png) | ![肘をひねった画面](docs/screenshot-blend-twist.png) |

青い点がUpperArm、オレンジの点がForeArmで変換した位置で、黄色の点がそれを0.7 : 0.3で混ぜた結果です。頂点シェーダーでは、この計算をすべての頂点に対して行います。

```glsl
vec4 p = vec4(position, 1.0);
vec4 skinned =
    weight.x * (boneMatrix[boneIndex.x] * p) +
    weight.y * (boneMatrix[boneIndex.y] * p) +
    weight.z * (boneMatrix[boneIndex.z] * p) +
    weight.w * (boneMatrix[boneIndex.w] * p);
```

位置を直線的に混ぜるため、角度が大きいほど関節が細くなります。ウェイトが0.5ずつの断面（赤い輪）では、いちばん細いところの太さが `cos(角度 / 2)` 倍になり、90度で71%、150度で26%、180度で0%です。

## 4. Bind Poseと逆バインド行列

| 使う | 使わない |
|---|---|
| ![逆バインド行列を使った画面](docs/screenshot-inverse-bind.png) | ![逆バインド行列を使わない画面](docs/screenshot-inverse-bind-off.png) |

```cpp
// SkinMatrix = CurrentBoneGlobalMatrix × InverseBindMatrix
result[bone] = globals[bone] * inverseBinds[bone];
```

逆バインド行列は、モデル空間の頂点を「ボーンから見た位置」に直します。省くと関節の位置が二重に足され、ForeArmの頂点は肘の位置（4.00）と同じ長さだけずれます。

## ファイル構成

| ファイル | 内容 |
|---|---|
| `SkinningSample.sln` | ソリューション |
| `SkinningSample/Skinning.h` | 行列、骨格、ウェイト、スキニングの計算と、腕のメッシュの作成 |
| `SkinningSample/GLRenderer.h` | シェーダーとOpenGLの描画 |
| `SkinningSample/main.cpp` | ウィンドウ、操作、アニメーション、数値やグラフの表示 |
| `docs/` | スクリーンショット、実行中の動画、アイキャッチ画像 |
