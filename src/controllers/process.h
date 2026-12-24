// OS ごとに違う作業（コマンドを動かす、共有ライブラリを読み込む）をまとめたもの。
// 実機プログラムの頭脳（air_firmware）と、差し込んだ頭脳（plugin_brain）の両方が使う
#pragma once
#include <string>

namespace rcj {

// シェルに渡す文字列を引用符で囲む
std::string shellQuote(const std::string& s);

// コマンドの出力を返す（エラーの文は捨てる。末尾の改行は取る）。失敗したら空
std::string captureCommand(const std::string& cmd);

// コマンドを動かし、出力（エラーの文も）を log の後ろに足す。成功したら true
bool runCommand(const std::string& cmd, std::string& log);

// CMake でプロジェクトをビルドする（build/CMakeCache.txt が無ければ設定から）。extraArgs は設定のときに足す引数
bool cmakeBuild(const std::string& sourceDir, const std::string& buildDir, const std::string& extraArgs, std::string& log,
                const std::string& targets = "");

// 共有ライブラリを 1 台ぶんだけ読み込んだもの。
// 同じファイルを 2 回読み込むと中身（グローバル変数）が共有されてしまうので、別名のコピーを作ってそれを読み込む
class PrivateLib {
public:
    PrivateLib() = default;
    PrivateLib(const PrivateLib&) = delete;
    PrivateLib& operator=(const PrivateLib&) = delete;
    ~PrivateLib();
    // lib のコピーを copyDir に作って読み込む。失敗したら false（err に理由）
    bool open(const std::string& lib, const std::string& copyDir, std::string& err);
    void* symbol(const char* name) const;
    bool loaded() const { return handle_ != nullptr; }

private:
    void* handle_ = nullptr;
    std::string copy_;
};

// 別のプログラム（子プロセス）を起動し、標準入力と標準出力で 1 行ずつやり取りする。
// 子の標準エラー出力は、そのままシミュレーターのターミナルに出る
class ChildProcess {
public:
    ChildProcess() = default;
    ChildProcess(const ChildProcess&) = delete;
    ChildProcess& operator=(const ChildProcess&) = delete;
    ~ChildProcess();  // 標準入力を閉じて終わるのを少し待ち、終わらなければ止める
    // command をシェル（Mac / Linux は sh、Windows は cmd）で、workDir（空ならいまのフォルダ）で動かす
    bool start(const std::string& command, const std::string& workDir, std::string& err);
    bool writeLine(const std::string& line);
    // 1 行読む（改行は含めない）。timeoutMs ミリ秒待っても来なければ、または子が終わっていれば false
    bool readLine(std::string& line, int timeoutMs);

private:
    void stop();
    std::string buf_;  // 読んだが、まだ 1 行になっていない分
#if defined(_WIN32)
    void* process_ = nullptr;
    void* job_ = nullptr;  // 子と、その先のプログラムをまとめて止めるための組
    void* in_ = nullptr;   // 子の標準入力へ書く口
    void* out_ = nullptr;  // 子の標準出力を読む口
#else
    int pid_ = -1;
    int in_ = -1;
    int out_ = -1;
#endif
};

// 共有ライブラリの名前の形（CMake が教えてくれる）
const char* sharedLibPrefix();
const char* sharedLibSuffix();

}  // namespace rcj
