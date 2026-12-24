// Mac（osascript）と Linux（zenity）で、フォルダやファイルを選ぶ画面を開くコマンドを作る
#pragma once
#include <filesystem>
#include <string>

#include "controllers/process.h"

namespace rcj {

// 場所や名前は、命令の文に埋め込まずに引数として渡す（引用符や $ が入っていても、命令として読まれないように）
inline std::string macOpenCommand(const std::string& prompt, const std::string& start, bool file) {
    return std::string("osascript -e 'on run argv' -e 'POSIX path of (choose ") + (file ? "file" : "folder") +
           " with prompt (item 1 of argv) default location (POSIX file (item 2 of argv)))' -e 'end run' " + shellQuote(prompt) + " " +
           shellQuote(start) + " 2>/dev/null";
}
inline std::string macSaveCommand(const std::string& prompt, const std::string& dir, const std::string& name) {
    return "osascript -e 'on run argv' -e 'POSIX path of (choose file name with prompt (item 1 of argv) default location "
           "(POSIX file (item 2 of argv)) default name (item 3 of argv))' -e 'end run' " +
           shellQuote(prompt) + " " + shellQuote(dir) + " " + shellQuote(name) + " 2>/dev/null";
}
inline std::string linuxOpenCommand(const std::string& prompt, const std::string& start, bool file) {
    return std::string("zenity --file-selection ") + (file ? "" : "--directory ") + shellQuote("--title=" + prompt) + " " +
           shellQuote("--filename=" + start + "/") + " 2>/dev/null";
}
inline std::string linuxSaveCommand(const std::string& prompt, const std::string& dir, const std::string& name) {
    return "zenity --file-selection --save --confirm-overwrite " + shellQuote("--title=" + prompt) + " " +
           shellQuote("--filename=" + dir + "/" + name) + " 2>/dev/null";
}

// 選ぶ画面で最初に開くフォルダ。path がフォルダならそこ、ファイルならそれがあるフォルダ。
// 無い場所（消したフォルダや「run: コマンド」）を渡すと画面が開かないので、そのときは fallback
inline std::string existingFolder(const std::string& path, const std::string& fallback) {
    std::error_code ec;
    const std::filesystem::path p(path);
    if (std::filesystem::is_directory(p, ec)) return path;
    if (std::filesystem::exists(p, ec) && p.has_parent_path()) return p.parent_path().string();
    return fallback;
}

}  // namespace rcj
