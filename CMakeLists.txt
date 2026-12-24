cmake_minimum_required(VERSION 3.16)
project(rcj-sim LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

# 版の名前。VERSION ファイルがあればその 1 行目（配る版。画面のタイトルに出す）、無ければ dev（開発中）
set(RCJ_VERSION "dev")
if(EXISTS ${CMAKE_SOURCE_DIR}/VERSION)
    file(STRINGS ${CMAKE_SOURCE_DIR}/VERSION RCJ_VERSION LIMIT_COUNT 1)
    # VERSION だけが変わった更新でも、次のビルドで読み直す
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${CMAKE_SOURCE_DIR}/VERSION)
endif()

# Visual Studio は日本語の文字を、パソコンの文字の形（日本語の Windows なら Shift_JIS）で読もうとするので、UTF-8 と教える
if(MSVC)
    add_compile_options(/utf-8)
endif()

option(RCJ_BUILD_VIEWER "画面つきのビューアをビルドする（raylib を使う）" ON)

# 物理・センサー・お手本の頭脳（画面に依存しない部分）
add_library(rcjsim_core STATIC
    src/sim/world.cpp
    src/controllers/simple_attacker.cpp
    src/controllers/simple_defender.cpp
    src/controllers/process.cpp
    src/controllers/plugin_brain.cpp
    src/controllers/process_brain.cpp
    src/controllers/git_version.cpp
    src/controllers/self_update.cpp
    src/controllers/air_loader.cpp
    src/app/team.cpp
)
target_include_directories(rcjsim_core PUBLIC src include)
if(MSVC)
    target_compile_options(rcjsim_core PRIVATE /W3)
else()
    target_compile_options(rcjsim_core PRIVATE -Wall -Wextra)
endif()
target_link_libraries(rcjsim_core PUBLIC ${CMAKE_DL_LIBS})  # 共有ライブラリを読み込む（Linux では -ldl が要る）

# ---- ほかのチームの頭脳を差し込めるようにする ----
# 約束は include/rcj_brain.h、頭脳のフォルダのビルドには cmake/RcjBrain.cmake を使う。
# お手本（examples/brain）はテストでも使うので、ここで一緒にビルドしておく
set(RCJ_BRAIN_OUTPUT_DIR ${CMAKE_BINARY_DIR}/examples/brain)
add_subdirectory(examples/brain)
# 実機のプログラムを書き換えずに頭脳にするお手本（つなぎ役。docs/firmware-bridge.md）
set(RCJ_BRAIN_OUTPUT_DIR ${CMAKE_BINARY_DIR}/examples/firmware)
add_subdirectory(examples/firmware/sim)

# AIR の実機プログラムを動かす部品が無いビルド（配布版など）では、何もしない代わりを使う
if(NOT RCJ_HAS_AIR)
    target_sources(rcjsim_core PRIVATE src/controllers/air_firmware_none.cpp)
endif()

# 画面の「再ビルド」ボタンと、ブランチ・コミットごとのビルドが使う: どこでどのコマンドを動かせばよいか
find_package(Git QUIET)
if(NOT GIT_EXECUTABLE)
    set(GIT_EXECUTABLE git)
endif()
target_compile_definitions(rcjsim_core PRIVATE
    RCJ_GIT="${GIT_EXECUTABLE}"
    RCJ_BUILD_DIR="${CMAKE_BINARY_DIR}"
    RCJ_CMAKE="${CMAKE_COMMAND}"
    RCJ_SOURCE_DIR="${CMAKE_SOURCE_DIR}"
    RCJ_FW_SUFFIX="${CMAKE_SHARED_LIBRARY_SUFFIX}"     # 共有ライブラリの名前の後ろ（.dylib / .so / .dll）
    RCJ_FW_PREFIX="${CMAKE_SHARED_LIBRARY_PREFIX}")    # 共有ライブラリの名前の前（lib）

# Visual Studio: 場所の名前を UTF-8 として扱う印を付ける（日本語の入ったフォルダに置いても動くように）
set(RCJ_MANIFEST)
if(MSVC)
    set(RCJ_MANIFEST ${CMAKE_SOURCE_DIR}/src/app/utf8.manifest)
endif()

add_executable(rcj_headless src/app/headless_main.cpp ${RCJ_MANIFEST})
target_link_libraries(rcj_headless PRIVATE rcjsim_core)

enable_testing()
add_executable(sim_test tests/sim_test.cpp ${RCJ_MANIFEST})
target_link_libraries(sim_test PRIVATE rcjsim_core)
target_compile_definitions(sim_test PRIVATE RCJ_EXAMPLE_BRAIN="$<TARGET_FILE:example_brain>"
                                           RCJ_FIRMWARE_BRAIN="$<TARGET_FILE:firmware_example>"
                                           RCJ_EXAMPLES_DIR="${CMAKE_SOURCE_DIR}/examples")
add_dependencies(sim_test example_brain firmware_example)
add_test(NAME sim_test COMMAND sim_test)
# 途中の失敗・変な値・変わった名前で、壊れたり固まったりしないかのテスト
add_executable(robust_test tests/robust_test.cpp ${RCJ_MANIFEST})
target_link_libraries(robust_test PRIVATE rcjsim_core)
target_compile_definitions(robust_test PRIVATE RCJ_HEADLESS="$<TARGET_FILE:rcj_headless>"
                                              RCJ_EXAMPLES_DIR="${CMAKE_SOURCE_DIR}/examples")
add_dependencies(robust_test rcj_headless)
add_test(NAME robust_test COMMAND robust_test)
# Teensy / Arduino の代役（src/firmware/shim）のテスト
add_executable(shim_test tests/shim_test.cpp src/firmware/shim/shim.cpp)
target_compile_features(shim_test PRIVATE cxx_std_17)
target_include_directories(shim_test PRIVATE src/firmware/shim include)
add_test(NAME shim_test COMMAND shim_test)

if(RCJ_BUILD_VIEWER)
    find_package(raylib 5.0 QUIET)
    if(NOT raylib_FOUND)
        # raylib が入っていなければ build フォルダの中にダウンロードして使う
        include(FetchContent)
        set(CMAKE_POLICY_VERSION_MINIMUM 3.5)
        set(BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
        set(BUILD_GAMES OFF CACHE BOOL "" FORCE)
        set(RCJ_EXTRACT_TIMESTAMP)
        if(CMAKE_VERSION VERSION_GREATER_EQUAL 3.24)  # 古い CMake はこの引数を知らず、URL の続きとして読んで止まる
            set(RCJ_EXTRACT_TIMESTAMP DOWNLOAD_EXTRACT_TIMESTAMP TRUE)
        endif()
        FetchContent_Declare(raylib
            URL https://github.com/raysan5/raylib/archive/refs/tags/5.5.tar.gz
            ${RCJ_EXTRACT_TIMESTAMP}
        )
        FetchContent_MakeAvailable(raylib)
    endif()
    add_executable(rcj_sim src/app/viewer_main.cpp src/app/file_dialog.cpp ${RCJ_MANIFEST})
    target_link_libraries(rcj_sim PRIVATE rcjsim_core raylib)
    # 画面の「更新」は rcj_sim だけを作り直すので、画面なしの rcj_headless も一緒に新しくする
    add_dependencies(rcj_sim rcj_headless)
    if(WIN32)
        target_link_libraries(rcj_sim PRIVATE ole32 shell32 uuid)  # フォルダやファイルを選ぶ画面
    endif()
    target_compile_definitions(rcj_sim PRIVATE RCJ_SOURCE_DIR="${CMAKE_SOURCE_DIR}" RCJ_VERSION="${RCJ_VERSION}")
    # 自分で作り直したときも、「更新のあとの作り直しが必要」の印（src/controllers/self_update.cpp）を消す
    add_custom_command(TARGET rcj_sim POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E remove -f ${CMAKE_SOURCE_DIR}/.git/rcj_update_pending VERBATIM)
endif()
