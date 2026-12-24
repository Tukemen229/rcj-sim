// 見るだけの巻き戻し。動いている間のロボットとボールの位置を少しずつ覚えておき、
// コマ送りモードの ← で前の様子を表示する（頭脳の中身は戻せないので、そこから続きを動かすことはしない）
#pragma once

#include <cstddef>
#include <deque>
#include <vector>

#include "sim/vec2.h"

namespace rcj {

struct HistoryRobot {
    Vec2 pos;
    double theta = 0;
    bool shown = true;  // フィールドにいたか（退場中・無効なら false）
};

struct HistoryFrame {
    double time = 0;
    Vec2 ball;
    std::vector<HistoryRobot> robots;
};

class History {
public:
    explicit History(size_t capacity = 3000) : capacity_(capacity) {}
    void clear() {
        frames_.clear();
        back_ = 0;
    }
    void record(const HistoryFrame& f) {
        frames_.push_back(f);
        while (frames_.size() > capacity_) frames_.pop_front();
        back_ = 0;  // 新しく進んだら、いまの表示に戻る
    }
    size_t size() const { return frames_.size(); }
    // 何コマ前を表示しているか（0 = いま）
    size_t back() const { return back_; }
    bool viewingPast() const { return back_ > 0; }
    // ← : 1 コマ前へ。いちばん古いところでは止まる
    void stepBack() {
        if (back_ + 1 < frames_.size()) back_++;
    }
    // → : 1 コマ先へ。いまに戻っていれば false（そのときは本当に 1 コマ進める）
    bool stepForward() {
        if (back_ == 0) return false;
        back_--;
        return true;
    }
    void toPresent() { back_ = 0; }
    const HistoryFrame* shown() const { return frames_.empty() ? nullptr : &frames_[frames_.size() - 1 - back_]; }

private:
    size_t capacity_;
    std::deque<HistoryFrame> frames_;
    size_t back_ = 0;
};

}  // namespace rcj
