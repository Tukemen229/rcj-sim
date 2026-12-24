// 自分の PC だけの設定（local.ini。画面で選んだチームの設定ファイルと、画面の大きさ。git には入れない）の読み書き
#pragma once
#include <cstdlib>
#include <fstream>
#include <string>

namespace rcj {

struct LocalSettings {
    std::string teamFile[2];  // 選んだチームの設定ファイル（[0] = 青、[1] = 黄。無ければ空）
    float uiScale = 0;        // 手で決めた画面の大きさの倍率（0 = 決めていない）

    // ファイルが無ければ、何も選んでいないまま
    void read(const std::string& path) {
        std::ifstream f(path);
        std::string line;
        while (std::getline(f, line)) {
            size_t eq = line.find('=');
            if (eq == std::string::npos || line[0] == '#') continue;
            const std::string key = trimmed(line.substr(0, eq)), val = trimmed(line.substr(eq + 1));
            if (key == "blue_team") teamFile[0] = val;
            if (key == "yellow_team") teamFile[1] = val;
            if (key == "ui_scale") uiScale = (float)std::atof(val.c_str());
        }
    }
    bool write(const std::string& path) const {
        std::ofstream f(path);
        if (!f) return false;
        f << "# rcj-sim の画面で選んだもの（自分の PC だけの設定。git には入れない）\n";
        f << "blue_team = " << teamFile[0] << "\n";
        f << "yellow_team = " << teamFile[1] << "\n";
        if (uiScale > 0) f << "ui_scale = " << uiScale << "\n";
        return (bool)f;
    }

private:
    static std::string trimmed(const std::string& t) {
        size_t a = t.find_first_not_of(" \t\r"), b = t.find_last_not_of(" \t\r");
        return a == std::string::npos ? "" : t.substr(a, b - a + 1);
    }
};

}  // namespace rcj
