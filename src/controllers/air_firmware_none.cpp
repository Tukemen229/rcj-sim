// AIR の実機プログラムを動かす部品（air_firmware.cpp と src/firmware/ のつなぎ役）が入っていないときの代わり。
// 何も読み込まず、AIR の頭脳を選んだロボットはお手本で動く（画面にも AIR の欄は出ない）
#include "air_firmware.h"

namespace rcj {

bool airFirmwareSupported() { return false; }
bool airFirmwareAvailable(AirSource) { return false; }
bool airFirmwareAvailable(AirRole, AirSource) { return false; }

std::unique_ptr<Controller> makeAirFirmware(AirRole, int, AirSource, const std::string&) { return nullptr; }

std::vector<AirVersion> listAirVersions(AirRole, int) { return {}; }
bool buildAirVersion(AirRole, const std::string&, std::string& commit, std::string& log) {
    commit.clear();
    log = "AIR firmware is not supported in this build\n";
    return false;
}

const char* airFirmwareSourceDir(AirRole) { return ""; }
const char* airFirmwareReferenceDir(AirRole) { return ""; }
bool setAirFirmwareSourceDir(AirRole, std::string, std::string& err) {
    err = "AIR firmware is not supported in this build";
    return false;
}
bool rebuildAirFirmware(std::string& log) {
    log = "AIR firmware is not supported in this build\n";
    return false;
}

}  // namespace rcj
