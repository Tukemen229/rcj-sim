// 動作確認用のお手本の頭脳。本番のアルゴリズムはこれを置き換えて試す。
#pragma once
#include <functional>
#include <memory>

#include "sim/controller.h"

namespace rcj {

std::unique_ptr<Controller> makeSimpleAttacker();
std::unique_ptr<Controller> makeSimpleDefender();

// 関数 1 つをそのまま頭脳として使う（テストや実験用）
class FnController : public Controller {
public:
    explicit FnController(std::function<Command(const SensorData&)> fn) : fn_(std::move(fn)) {}
    const char* name() const override { return "fn"; }
    Command update(const SensorData& s) override { return fn_(s); }

private:
    std::function<Command(const SensorData&)> fn_;
};

}  // namespace rcj
