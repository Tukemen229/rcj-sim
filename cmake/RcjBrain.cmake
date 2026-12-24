# 自分のチームの頭脳を rcj-sim に差し込むための CMake の道具。
# 頭脳のフォルダの CMakeLists.txt から、次のように使う（examples/brain/CMakeLists.txt を参照）。
#
#   include(${RCJ_SIM_DIR}/cmake/RcjBrain.cmake)
#   rcj_add_brain(my_brain src/brain.cpp src/motor.cpp)
#
# RCJ_SIM_DIR（rcj-sim のフォルダ）は、シミュレーターがビルドするときに渡してくれる。
# できた共有ライブラリは ${RCJ_BRAIN_OUTPUT_DIR}（既定は build の中の rcj_brain/）に置かれ、シミュレーターはそこから読み込む。

get_filename_component(RCJ_SIM_DIR ${CMAKE_CURRENT_LIST_DIR}/.. ABSOLUTE)
if(NOT DEFINED RCJ_BRAIN_OUTPUT_DIR)
    set(RCJ_BRAIN_OUTPUT_DIR ${CMAKE_BINARY_DIR}/rcj_brain)
endif()

function(rcj_add_brain name)
    add_library(${name} SHARED ${ARGN})
    target_include_directories(${name} PRIVATE ${RCJ_SIM_DIR}/include)
    if(NOT CMAKE_CXX_STANDARD)
        set_target_properties(${name} PROPERTIES CXX_STANDARD 17)
    endif()
    if(MSVC)
        target_compile_options(${name} PRIVATE /utf-8)  # 日本語のコメントや文字を、そのまま UTF-8 として読む
    endif()
    # $<1:...> は、Visual Studio が Debug / Release のフォルダを足さないようにするため
    set_target_properties(${name} PROPERTIES
        LIBRARY_OUTPUT_DIRECTORY $<1:${RCJ_BRAIN_OUTPUT_DIR}>
        RUNTIME_OUTPUT_DIRECTORY $<1:${RCJ_BRAIN_OUTPUT_DIR}>
        C_VISIBILITY_PRESET hidden
        CXX_VISIBILITY_PRESET hidden)
endfunction()
