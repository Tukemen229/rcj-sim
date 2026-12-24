# rcj-sim の始め方

ロボカップジュニア サッカー（LW）用の 2D シミュレーターです。
自分のロボットの頭脳（プログラム）を差し込んで、AIR のロボット（世界大会のときの版と、2026 年 12 月の版）と対戦させたりできます。

## 1. 準備（Windows）
次の 3 つを入れます（1 回だけ）。
1. **Git**: https://git-scm.com/ からダウンロードして、そのまま「Next」で入れる。
2. **Visual Studio Community**（無料）: https://visualstudio.microsoft.com/ja/ から入れる。
   入れる途中の画面で **「C++ によるデスクトップ開発」** にチェックを入れる（CMake も一緒に入る）。数 GB あるので時間がかかります。
3. （Python で頭脳を書くなら）**Python**: https://www.python.org/ から入れる。最初の画面で「Add python.exe to PATH」にチェック。

Mac と Linux の人は、[README](../README.md) の「必要なもの」を見てください。

## 2. 取ってくる（clone）
1. スタートメニューから **「Developer PowerShell for VS」** を開く（以下のコマンドはすべてここで打つ）。
1. 置きたいフォルダへ移ってから、取ってくる。
   ```
   cd ~\Documents
   git clone https://github.com/Tukemen229/rcj-sim.git
   cd rcj-sim
   ```
   GitHub へのログインを聞かれたら、ブラウザでログインする。

## 3. ビルドして起動する
```
cmake -S . -B build
cmake --build build --config Release --parallel
.\build\Release\rcj_sim.exe
```
1 行目は、初回だけ描画の部品をダウンロードするので数分かかります。画面の使い方は [README](../README.md) にあります。

## 4. まず試してほしいこと
次のことを試して、うまくいかなかったものを教えてください。
- [ ] 画面が出て、「再生 [SPACE]」でロボットが動く
- [ ] 右の「青: AIR [3]」のまま動かすと、AIR のロボットが動く（右の欄に「AIR Attack (DCX)」と出る）
- [ ] 「機体の設定変更 [E]」の「AIR 12月(引退後) ▼」で、7月(世界大会) の版に切り替えられる
- [ ] 「機体の設定変更 [E]」→「青の設定」で、ファイルを選ぶ画面が開き、`examples\teams\three_wheels.team` を選ぶと 3 輪のロボットになる
- [ ] 「青: …[3]」を押して「差し込み」にし、「C/C++ のフォルダ」で `examples\brain` を選ぶと、ビルドしてから動く
- [ ] （Python を入れた人）「Python など」で `examples\brain_python\brain.py` を選ぶと動く
- [ ] テスト: `.\build\Release\sim_test.exe` の最後に `all tests passed` と出る

自分の頭脳の作り方は [docs/brain-plugin.md](brain-plugin.md)（C/C++）、[docs/brain-process.md](brain-process.md)（Python など）、
実機のプログラムをそのまま動かすなら [docs/firmware-bridge.md](firmware-bridge.md) を見てください。

## 自分の実機プログラムを動かしたい人へ（つなぎ役）
Teensy / Arduino 用に書いた実機のプログラム（PlatformIO のプロジェクト）を、**1 行も書き換えずに** 動かせます。
シミュレーターが Teensy の代わりをするので、自分の基板の約束（どの Serial にどんなデータが届くか、モーターのピンなど）を
「つなぎ役」というファイルに書くだけです。詳しい書き方は [docs/firmware-bridge.md](firmware-bridge.md) にあります。

1. **まずお手本で試す**: 「青: …[3]」を押して「差し込み」にし、「C/C++ のフォルダ」で `examples\firmware\sim` を選ぶ。
   ビルドが終わると、右の欄に「Firmware Example」と出て動く（中身は `examples\firmware\robot` の、どこかのチームの実機プログラムの見本）。
2. **お手本をコピーする**: `examples\firmware\sim` のフォルダを、好きな場所にコピーする（例: `Documents\my_robot_sim`）。
3. **場所を書き換える**: コピーした `CMakeLists.txt` の `PROJECT ../robot` を、自分の実機のプロジェクト（`src` と `lib` のあるフォルダ）にする。
   Windows でも区切りは `/` で書く（例: `PROJECT C:/Users/名前/Documents/PlatformIO/Projects/my_robot`）。
4. **基板の約束を書く**: コピーした `bridge.cpp` を、自分の基板に合わせて書き換える。
   - ボールなどのセンサーの基板が、どの Serial に、どんな並びのバイトを送ってくるか
   - ラインセンサーをどのピンで読むか、白線ならいくつになるか
   - モーター・キッカーのピン、ドリブラーがあればそのピン（書き方は [docs/firmware-bridge.md](firmware-bridge.md) の「ドリブラー」）
5. **画面で選ぶ**: 「C/C++ のフォルダ」で、コピーしたフォルダ（`my_robot_sim`）を選ぶ。書き換えたら「再ビルド [U]」で作り直す。

- 実機のプロジェクトのフォルダには何も書き込みません。
- ビルドで「○○.h が無い」と止まったら、シミュレーターに代役の無い部品です（I2C のセンサーなど）。
  [docs/firmware-bridge.md](firmware-bridge.md) の「うまくいかないとき」を見るか、エラーの文を送ってください。
- ロボットが回り続ける・ボールの方へ行かないときは、角度やモーターの向き（符号）がずれています。同じく「うまくいかないとき」を見てください。

## 5. 新しい版にする
画面の右の欄の一番下に「更新（○ 件）」が出たら、押すだけで新しい版になります。
うまくいかないときは、同じフォルダで次を打ちます。
```
git pull
cmake --build build --config Release --parallel
```
自分のファイルを書き換えていて `git pull` で止まったときは、教えてください。

## 6. 困ったとき・気づいたこと
GitHub の `rcj-sim` のページの **Issues** →「New issue」で教えてください。
次のことが書いてあると助かります。
- 使っている PC（Windows / Mac / Linux）
- 何をしたら、どうなったか（できれば画面の写真）
- ビルドで止まったときは、PowerShell に出た文字（`error` の行のまわり）
