// 画面なしで試合を進め、途中経過を文字で出す。使い方: rcj_headless [秒数] [乱数の種] [青の台数] [黄の台数] [青の頭脳] [黄の頭脳]
// 頭脳は sample（お手本）か air（AIR の実機プログラム）、差し込む頭脳の場所（共有ライブラリのファイルか、
// CMakeLists.txt のあるフォルダ。アタッカーとディフェンスの両方に載せる）、またはチームの設定ファイル（.team）。省略すると sample。
// 差し込む頭脳の場所の後ろに「@版」を付けると、その git のブランチかコミットを取り出して使う（例: ~/team/brain@main）
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <string>
#include <vector>

#include "scenario.h"

int main(int argc, char** argv) {
    double seconds = argc > 1 ? std::atof(argv[1]) : 60.0;
    unsigned seed = argc > 2 ? (unsigned)std::atoi(argv[2]) : 1;

    rcj::World w(seed);
    auto brain = [&](int i) {
        std::string arg = argc > i ? argv[i] : "sample";
        if (arg == "sample") return rcj::TeamBrain(rcj::Brain::Sample);
        if (arg.size() > 5 && arg.substr(arg.size() - 5) == ".team") {  // チームの設定ファイル
            rcj::TeamBrain t;
            std::string err;
            if (!rcj::loadTeamFile(arg, t, err)) {
                std::printf("%s: %s\nusing the sample brains instead\n", arg.c_str(), err.c_str());
                return rcj::TeamBrain(rcj::Brain::Sample);
            }
            const std::string dirs[2] = {t.plugin[0], t.plugin[1]};
            for (int r = 0; r < 2; r++) {
                std::string log;
                if (!rcj::isBrainProject(dirs[r]) || (r == 1 && dirs[1] == dirs[0]) || rcj::buildBrainProject(dirs[r], log)) continue;
                std::printf("%sbuild failed: %s\nusing the sample brain instead\n", log.c_str(), dirs[r].c_str());
                // 前にビルドした古い頭脳で動かさない（空 = お手本）
                for (int k = 0; k < 2; k++)
                    if (dirs[k] == dirs[r]) t.plugin[k].clear();
            }
            return t;
        }
        if (arg == "air" || arg.rfind("air@", 0) == 0) {
            if (!rcj::airUsable()) std::printf("AIR firmware is not built; using the sample brains instead\n");
            if (rcj::airFirmwareSupported()) return rcj::TeamBrain(rcj::Brain::Air);
            // 配る版: 組み立て済みの AIR。「air@2026-07」のように版を選べる（無い版なら、いちばん新しい版）
            const std::string version = arg == "air" ? "" : arg.substr(4);
            bool found = version.empty();
            for (const rcj::AirVersion& v : rcj::listAirOpponents(rcj::AirRole::Attack)) found = found || v.ref == version;
            if (!found) std::printf("no such AIR version: %s; using the newest one\n", version.c_str());
            return rcj::airOpponentTeam(version, rcj::airOpponentDir());
        }
        // 「場所@版」なら、その git のブランチかコミットを取り出してビルドする（例: ~/team/brain@main）
        size_t at = arg.rfind('@');
        std::error_code ec;
        if (at != std::string::npos && at > 0 && !std::filesystem::exists(arg, ec)) {
            std::string src = arg.substr(0, at), ref = arg.substr(at + 1), commit, path, log;
            std::printf("building %s at %s ...\n", src.c_str(), ref.c_str());
            if (!rcj::buildBrainVersion(src, ref, commit, path, log)) {
                std::printf("%sbuild failed; using the sample brains instead\n", log.c_str());
                return rcj::TeamBrain(rcj::Brain::Sample);
            }
            rcj::TeamBrain b(rcj::Brain::Plugin);
            b.plugin[0] = b.plugin[1] = path;
            return b;
        }
        if (rcj::isBrainProject(arg)) {  // フォルダならビルドしてから
            std::string log;
            std::printf("building %s ...\n", arg.c_str());
            if (!rcj::buildBrainProject(arg, log)) {
                std::printf("%sbuild failed; using the sample brains instead\n", log.c_str());
                return rcj::TeamBrain(rcj::Brain::Sample);
            }
        }
        rcj::TeamBrain b(rcj::Brain::Plugin);
        b.plugin[0] = b.plugin[1] = arg;
        return b;
    };
    rcj::setupMatch(w, argc > 3 ? std::atoi(argv[3]) : 2, argc > 4 ? std::atoi(argv[4]) : 2, brain(5), brain(6));
    for (const rcj::Robot& r : w.robots) std::printf("%s = %s\n", r.label.c_str(), r.ctrl ? r.ctrl->name() : "-");

    const double dt = 0.001;
    double nextReport = 0;
    int seenCalls = 0;  // これまでに表示したプッシング・マルチプルディフェンスの回数
    std::vector<int> seen(w.robots.size(), 0);
    while (w.time < seconds) {
        std::vector<rcj::Vec2> before;
        for (const rcj::Robot& r : w.robots) before.push_back(r.pos);
        w.step(dt);
        for (size_t i = 0; i < w.robots.size(); i++) {
            const rcj::Robot& r = w.robots[i];
            if (r.penalties == seen[i]) continue;
            seen[i] = r.penalties;
            std::printf("t=%5.1fs  %s out of bounds (%s) at (%.2f, %.2f)\n", w.time, r.label.c_str(), r.out_reason,
                        before[i].x, before[i].y);
        }
        if (w.pushing_calls + w.multiple_defense_calls != seenCalls) {
            seenCalls = w.pushing_calls + w.multiple_defense_calls;
            std::printf("t=%5.1fs  %s\n", w.time, w.last_call);
        }
        if (w.time >= nextReport) {
            std::printf("t=%5.1fs  score %d-%d  ball(%.2f, %.2f)", w.time, w.score[0], w.score[1],
                        w.ball.pos.x, w.ball.pos.y);
            for (const rcj::Robot& r : w.robots) {
                if (r.onField()) std::printf("  %s(%.2f, %.2f)", r.label.c_str(), r.pos.x, r.pos.y);
                else std::printf("  %s(out %2.0fs)   ", r.label.c_str(), r.penalty_left);
            }
            std::printf("\n");
            nextReport += 5.0;
        }
    }
    std::printf("final score %d-%d  (ball resets by referee: %d)\n", w.score[0], w.score[1], w.ball_resets);
    {   // 行動ログの件数（種類ごと）
        int n[11] = {};
        for (const rcj::RobotEvent& e : w.robot_log) n[e.kind]++;
        std::printf("robot log %zu: kick %d miss %d catch %d release %d found %d lost %d lineOn %d lineOff %d dribOn %d dribOff %d state %d\n",
                    w.robot_log.size(), n[0], n[1], n[2], n[3], n[4], n[5], n[6], n[7], n[8], n[9], n[10]);
    }
    std::printf("pushing: %d  multiple defense: %d\n", w.pushing_calls, w.multiple_defense_calls);
    std::printf("out of bounds:");
    for (const rcj::Robot& r : w.robots) std::printf("  %s %d", r.label.c_str(), r.penalties);
    std::printf("\n");
    return 0;
}
