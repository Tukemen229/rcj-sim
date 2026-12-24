#include "file_dialog.h"

#include <cstdio>
#include <filesystem>

#include "dialog_command.h"

#if defined(_WIN32)
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#include <shobjidl.h>
#endif

namespace rcj {

#if defined(_WIN32)

namespace {

std::wstring widen(const std::string& utf8) {
    int n = MultiByteToWideChar(CP_UTF8, 0, utf8.c_str(), -1, nullptr, 0);
    std::wstring w(n > 0 ? n - 1 : 0, L'\0');
    if (n > 0) MultiByteToWideChar(CP_UTF8, 0, utf8.c_str(), -1, w.data(), n);
    return w;
}

// Windows の「開く」「フォルダーの選択」「名前を付けて保存」の画面。返す場所は、ほかのところと同じく std::filesystem の文字の形
std::string runDialog(bool save, bool folder, const char* prompt, const std::string& start, const std::string& name) {
    std::string out;
    HRESULT init = CoInitializeEx(nullptr, COINIT_APARTMENTTHREADED | COINIT_DISABLE_OLE1DDE);
    IFileDialog* dlg = nullptr;
    HRESULT hr = save ? CoCreateInstance(CLSID_FileSaveDialog, nullptr, CLSCTX_INPROC_SERVER, IID_IFileSaveDialog, (void**)&dlg)
                      : CoCreateInstance(CLSID_FileOpenDialog, nullptr, CLSCTX_INPROC_SERVER, IID_IFileOpenDialog, (void**)&dlg);
    if (SUCCEEDED(hr)) {
        DWORD opts = 0;
        dlg->GetOptions(&opts);
        dlg->SetOptions(opts | FOS_FORCEFILESYSTEM | (folder ? FOS_PICKFOLDERS : 0) | (save ? FOS_OVERWRITEPROMPT : 0));
        dlg->SetTitle(widen(prompt).c_str());
        if (!name.empty()) dlg->SetFileName(widen(name).c_str());
        std::error_code ec;
        std::filesystem::path dir = std::filesystem::absolute(std::filesystem::path(start), ec).make_preferred();
        IShellItem* item = nullptr;
        if (!ec && SUCCEEDED(SHCreateItemFromParsingName(dir.wstring().c_str(), nullptr, IID_PPV_ARGS(&item)))) {
            dlg->SetFolder(item);
            item->Release();
        }
        // シミュレーターの窓を持ち主にする: 選び終わるまで選ぶ画面が前に出たままになり、シミュレーターの窓は触れない
        if (SUCCEEDED(dlg->Show(GetActiveWindow())) && SUCCEEDED(dlg->GetResult(&item))) {
            PWSTR path = nullptr;
            if (SUCCEEDED(item->GetDisplayName(SIGDN_FILESYSPATH, &path))) {
                try {
                    out = std::filesystem::path(path).string();
                } catch (...) {  // いまの文字の形で書けない文字が入っている
                    out.clear();
                }
                CoTaskMemFree(path);
            }
            item->Release();
        }
        dlg->Release();
    }
    if (SUCCEEDED(init)) CoUninitialize();
    return out;
}

}  // namespace

std::string chooseFolder(const char* prompt, const std::string& start, bool file) {
    return runDialog(false, !file, prompt, existingFolder(start, RCJ_SOURCE_DIR), "");
}

std::string chooseSaveFile(const char* prompt, const std::string& dir, const std::string& name) {
    return runDialog(true, false, prompt, existingFolder(dir, RCJ_SOURCE_DIR), name);
}

#else

namespace {

// コマンドが標準出力に書いた 1 行（選んだ場所）を返す
std::string runPicker(const std::string& cmd) {
    std::string out;
    if (cmd.empty()) return out;
    FILE* p = popen(cmd.c_str(), "r");
    if (!p) return out;
    char buf[1024];
    while (std::fgets(buf, sizeof buf, p)) out += buf;
    pclose(p);
    while (!out.empty() && (out.back() == '\n' || out.back() == '\r')) out.pop_back();
    return out;
}

}  // namespace

std::string chooseFolder(const char* prompt, const std::string& start, bool file) {
#if defined(__APPLE__)
    return runPicker(macOpenCommand(prompt, existingFolder(start, RCJ_SOURCE_DIR), file));
#else
    return runPicker(linuxOpenCommand(prompt, existingFolder(start, RCJ_SOURCE_DIR), file));
#endif
}

std::string chooseSaveFile(const char* prompt, const std::string& dir, const std::string& name) {
#if defined(__APPLE__)
    return runPicker(macSaveCommand(prompt, existingFolder(dir, RCJ_SOURCE_DIR), name));
#else
    return runPicker(linuxSaveCommand(prompt, existingFolder(dir, RCJ_SOURCE_DIR), name));
#endif
}

#endif

}  // namespace rcj
