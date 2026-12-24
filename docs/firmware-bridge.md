# 自分の実機プログラムを、書き換えずに動かす（つなぎ役）

[brain-plugin.md](brain-plugin.md) の頭脳は、`rcj_brain.h` の約束に合わせて書く。
ここでは、Teensy / Arduino 用に書いた **実機のプログラム（PlatformIO のプロジェクト）を、1 行も書き換えずに** 動かす方法を書く。

シミュレーターは Arduino の代役（`millis()`、ピン、シリアル、IMU の BNO055、Servo など。一覧は最後の「できること・できないこと」）を用意している。
実機のプログラムは、Teensy の上で動いているつもりのまま動く。足りないのは「自分の基板の約束」だけで、それを **つなぎ役** に書く。

- センサーの基板がどの Serial に、どんな並びのバイトを送ってくるか
- ラインセンサーがどのピンで、白線ならいくつになるか
- モーターをどのピンで、どう回しているか
- キッカーのピン
- ドリブラーのピン（ドリブラーがあれば）


## いちばん早い始め方
1. `examples/firmware/sim/` をフォルダごと好きな場所へコピーする（例: `~/my_team/sim_bridge/`）。
   となりの `examples/firmware/robot/` は「どこかのチームの実機プログラム」のお手本。
2. `CMakeLists.txt` の `PROJECT` を、自分の実機のプロジェクト（`src/` と `lib/` のあるフォルダ）にする。
3. `bridge.cpp` を、自分の基板の約束に合わせて書き換える（下の「つなぎ役の書き方」）。
4. `rcj_sim` の「機体の設定変更 [E]」で、青か黄を「差し込み」にして、「C/C++ のフォルダ」でコピーしたフォルダ（`sim_bridge`）を選ぶ。

実機のプログラムを書き換えたら「再ビルド [U]」で作り直す。git の版選び（[brain-plugin.md](brain-plugin.md)）も使える。
ただし、つなぎ役と実機のプログラムを同じ git のリポジトリに入れて、`PROJECT` を `../robot` のような相対の場所で書いたときだけ。
`C:/…` や `/Users/…` のような絶対の場所で書くと、どの版を選んでも、実機のプログラムはいまのファイルが使われる。

## CMakeLists.txt
```cmake
cmake_minimum_required(VERSION 3.16)
project(my_robot LANGUAGES C CXX)
if(NOT RCJ_SIM_DIR)
    set(RCJ_SIM_DIR /path/to/rcj-sim)   # シミュレーターがビルドするときは自動で渡される
endif()
include(${RCJ_SIM_DIR}/cmake/RcjFirmware.cmake)
rcj_add_firmware_brain(my_robot
    PROJECT ../my_robot        # 実機のプロジェクト（この CMakeLists.txt からの相対でもよい）
    BRIDGE bridge.cpp          # つなぎ役（いくつ並べてもよい）
    SKIP Pixy2                 # lib/ の中で、コンパイルしないライブラリ（無くてもよい）
    INCLUDE stubs)             # 代役の無い部品のために自分で書いた .h の置き場所（無くてもよい）
```
実機のプロジェクトの `src/` と `lib/` の下（`lib/名前/` と `lib/名前/src/`）の `.cpp` / `.c` を全部コンパイルする。
`src/` と `lib/名前/src/` は、中をさらにフォルダで分けていてもよい。
実機のフォルダには何も書き込まない（ビルドは rcj-sim の `build/brains/` の中）。

## つなぎ役の書き方
`include/rcj_firmware.h` を include して、`rcj_brain.h` の `rcj_setup()` / `rcj_loop()` を書く。

```cpp
#include <rcj_firmware.h>

RCJ_EXPORT void rcj_setup(const RcjRobotInfo* info) {
    rcj_fw::setDigital(11, HIGH);   // スイッチなど、最初のピンの値
    setup();                        // 実機の setup()
}

RCJ_EXPORT void rcj_loop(const RcjSensors* s, RcjCommand* c) {
    rcj_fw::setTime(s->time_ms);           // millis()
    rcj_fw::setHeading(s->heading_deg);    // BNO055 の向き

    uint8_t ball[3] = {0xFF, (uint8_t)(s->ball_angle / 2), (uint8_t)s->ball_strength};
    Serial2.feed(ball, 3);                 // ボールの基板が Serial2 に送ってくるもの

    rcj_fw::setAnalog(A0, s->line[0] ? 900 : 100);   // ラインセンサー

    loop();                                // 実機の loop() を 1 回
    rcj_fw::runSerialEvents();             // Teensy と同じく、届いたシリアルの serialEvent() を呼ぶ

    c->motor[0] = (rcj_fw::digital(2) ? 1 : -1) * rcj_fw::pwm(3);   // モーターのピンを読む
    c->kick = rcj_fw::digital(10);
    c->dribble = rcj_fw::servoUs(12) > 1100;  // ドリブラー（ESC のパルス幅）
}
```

| 道具 | 中身 |
| --- | --- |
| `rcj_fw::setTime(ms)` | `millis()` / `micros()` の時刻 |
| `rcj_fw::setHeading(deg)` | BNO055 が返す向き（`RcjSensors::heading_deg` をそのまま渡せば 0〜360 に直す） |
| `SerialN.feed(bytes, n)` | センサーの基板が SerialN に送ってくるバイト列を積む（`Serial`〜`Serial8`） |
| `rcj_fw::setAnalog(pin, v)` / `setDigital(pin, v)` | `analogRead` / `digitalRead` が返す値。`setDigital` で値が変わると、`attachInterrupt` で登録した関数も呼ばれる |
| `rcj_fw::onAnalogRead(fn)` | `analogRead` の値をその場で決める関数（マルチプレクサで切り替えて読むラインセンサーなど） |
| `rcj_fw::pwm(pin)` / `digital(pin)` | 実機が `analogWrite` / `digitalWrite` で書いた値（モーター・キッカー・ドリブラー） |
| `rcj_fw::servoUs(pin)` | 実機が `Servo` の `write` / `writeMicroseconds` で書いたパルス幅 [µs]（ドリブラーの ESC。書いていなければ 0） |
| `rcj_fw::runSerialEvents()` | 届いたシリアルの `serialEvent()`〜`serialEvent8()` を呼ぶ（書いていないものは何もしない） |

### 角度と符号
- シミュレーターの角度は、正面 0 度・時計回りがプラス。自分のセンサーが反時計回りなら、つなぎ役で `360 - 角度` にする。
- `c->motor[i]` は、`RcjRobotInfo::wheel_angle_deg[i]` の位置の車輪（既定は 45, 135, 225, 315 度）。
  プラスで、上から見てロボットを時計回りに回す向きに地面を蹴る。配線の都合で符号や順番が違うなら、つなぎ役で直す。
- ラインセンサーの個数や位置が違うときは、`RcjRobotInfo::line_angle_deg` から一番近いものを選ぶ（お手本の `rcj_setup()`）。
  チームの設定ファイル（[team-file.md](team-file.md)）で `line_sensors` を自分の個数にしてもよい。

### ドリブラー
`c->dribble` を 1 にしている間、シミュレーターのドリブラーが回る（正面のすぐ前のボールを口元へ引き寄せ、離しにくくする）。
シミュレーターには「ドリブラーがあるか」という設定は無く、つなぎ役が 1 にしなければ無いのと同じ。
実機のプログラムがドリブラーをどう回しているかに合わせて、どれか 1 つを書く。

| 実機での回し方 | つなぎ役に書くこと |
| --- | --- |
| ESC を `Servo` で回す（`writeMicroseconds(1300)` など） | `c->dribble = rcj_fw::servoUs(ピン) > 止めるときと回すときの間の値;` |
| モータードライバーを `analogWrite` で回す | `c->dribble = rcj_fw::pwm(ピン) > 0;` |
| リレーなどを `digitalWrite` で入・切する | `c->dribble = rcj_fw::digital(ピン) == HIGH;` |

ESC で、止めるときのほうがパルス幅が大きい（例: 止める 1500µs、回す 1400µs）なら、`<` で比べる。
ESC に自分でパルスを出していて（`IntervalTimer` など）`Servo` を使っていないときは、実機のプログラムの変数
（パルス幅を覚えているもの）を `extern` で読めば判断できる。

### うまくいかないとき
- **ロボットが回り続ける**: モーターの符号か、コンパスの向き（時計回りがプラス）が逆。
- **ボールの方へ行かない**: ボールの角度の向き（時計回り / 反時計回り）か、0 度の位置がずれている。
- **ビルドで `○○.h が無い`**: 代役の無い部品（I2C のセンサーなど）。`INCLUDE` のフォルダに、同じ名前で中身が空の関数を書いた
  `.h` を置くか、`SKIP` でそのライブラリを外す。
- **`delay()` を待っているはずの処理**: 代役の `delay()` は何もしない（時間はシミュレーターが進める）。
  `while (millis() - t < 100) {}` のように時間を待つ書き方は、その場で止まってしまうので避けるか、つなぎ役で起動の前に済ませる。

## できること・できないこと
次のものは代役があり、書き換えずにビルドが通る（中身は `src/firmware/shim/`、テストは `tests/shim_test.cpp`）。

| 種類 | 使えるもの |
| --- | --- |
| 時間 | `millis` `micros` `elapsedMillis` `elapsedMicros`（`delay` は待たずに通り過ぎる） |
| ピン | `pinMode`（`INPUT_PULLUP` のピンは、つなぎ役が値を決めるまで HIGH = 押されていない）、`digitalRead` `digitalWrite` `digitalToggle`（`〜Fast` も）、`analogRead` `analogWrite`、`attachInterrupt` |
| 数 | `map` `constrain` `random` `randomSeed` `sq` `bitRead` `highByte` など |
| 文字 | `String`、`F("…")` |
| シリアル | `Serial`〜`Serial8` の `read` `readBytes` `readStringUntil` `parseInt` `print` `printf` など（送ったものは捨てる） |
| 部品 | BNO055、Servo、EEPROM（ロボットを作り直すたびに新品に戻る） |

ビルドは通るが、中身は動かないもの:
- **I2C（`Wire`）と `SPI`**: 送ったものは捨て、読むと「何も届いていない」になる。値が要る部品は、`INCLUDE` の `.h` で代わりを書く。
- **`IntervalTimer`**: 登録した関数は呼ばれない。`tone` は音が出ず、`pulseIn` はいつも 0 を返す。
- **`analogReadResolution` / `analogWriteResolution`**: 何もしない。`analogWrite` の値は書いたまま届くので、0〜255 以外の細かさで書いているなら、つなぎ役で直す（1023 までなら `/ 4`）。

代役が無いもの:
- ESP32 や STM32 にしか無い機能、レジスタの直接の読み書き、BNO055 以外の IMU などの部品のライブラリ。自分で代役（`INCLUDE` の `.h`）を足す必要がある。
