// フォルダやファイルを選ぶ画面（OS の標準のもの）。選んでいる間はシミュレーションも止まる。
// 画面の部品（raylib）と Windows の部品は名前がぶつかるので、別のファイルにしてある
#pragma once
#include <string>

namespace rcj {

// フォルダ（file が true ならファイル）を選ぶ。start は最初に開く場所。やめたら空を返す
std::string chooseFolder(const char* prompt, const std::string& start, bool file = false);

// 保存するファイルの名前を決める。dir は最初に開く場所、name は最初に入れておく名前。やめたら空を返す
std::string chooseSaveFile(const char* prompt, const std::string& dir, const std::string& name);

}  // namespace rcj
