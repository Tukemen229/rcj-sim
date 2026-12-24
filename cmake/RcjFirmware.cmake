# 自分のチームの実機プログラム（PlatformIO / Arduino のプロジェクト）を、書き換えずに rcj-sim の頭脳にするための CMake の道具。
# 頭脳のフォルダの CMakeLists.txt から、次のように使う（examples/firmware/sim/CMakeLists.txt を参照）。
#
#   include(${RCJ_SIM_DIR}/cmake/RcjFirmware.cmake)
#   rcj_add_firmware_brain(my_robot
#       PROJECT ../my_robot          # 実機のプロジェクト（src/ と lib/ のあるフォルダ。この CMakeLists.txt からの相対でもよい）
#       BRIDGE bridge.cpp            # 自分の基板のつなぎ役（いくつ並べてもよい）
#       SKIP Adafruit_BNO055         # lib/ の中で、代役を使うのでコンパイルしないライブラリ（無くてもよい）
#       INCLUDE stubs)               # 代役の無い部品のために自分で書いた .h の置き場所（無くてもよい。いちばん先に探す）
#
# 実機のプロジェクトの src/ と lib/ の下の .cpp / .c を全部コンパイルし、Arduino の代役（src/firmware/shim）と
# つなぎ役と一緒に、1 つの頭脳（共有ライブラリ）にする。実機のプロジェクトには何も書き込まない。

include(${CMAKE_CURRENT_LIST_DIR}/RcjBrain.cmake)

# tree のプロジェクト（src/ と lib/）の .cpp / .c と、ヘッダーを探すフォルダを集める。skip は lib/ の中で外すライブラリの名前。
# ほかの実機プログラムのビルド（cmake/ の中のほかの道具）からも使う
function(rcj_firmware_sources tree skip out_srcs out_incs)
    # CONFIGURE_DEPENDS: ファイルやフォルダを足したり消したりしても、次のビルドで拾い直す
    # src/ の中は、PlatformIO と同じく、フォルダで分けてあっても全部集める
    file(GLOB_RECURSE srcs CONFIGURE_DEPENDS ${tree}/src/*.cpp ${tree}/src/*.c)
    set(incs ${tree}/include ${tree}/src)
    file(GLOB lib_dirs LIST_DIRECTORIES true CONFIGURE_DEPENDS ${tree}/lib/*)
    foreach(d ${lib_dirs})
        get_filename_component(lib_name ${d} NAME)
        if(NOT IS_DIRECTORY ${d} OR lib_name IN_LIST skip)
            continue()
        endif()
        # PlatformIO のライブラリは、ファイルを直に置く形と、src/ の下に置く形の両方がある
        file(GLOB lib_srcs CONFIGURE_DEPENDS ${d}/*.cpp ${d}/*.c)
        file(GLOB_RECURSE lib_deep CONFIGURE_DEPENDS ${d}/src/*.cpp ${d}/src/*.c)
        list(APPEND lib_srcs ${lib_deep})
        list(APPEND srcs ${lib_srcs})
        list(APPEND incs ${d})
        if(IS_DIRECTORY ${d}/src)
            list(APPEND incs ${d}/src)
        endif()
    endforeach()
    set(${out_srcs} ${srcs} PARENT_SCOPE)
    set(${out_incs} ${incs} PARENT_SCOPE)
endfunction()

function(rcj_add_firmware_brain name)
    cmake_parse_arguments(FW "" "PROJECT" "BRIDGE;SKIP;INCLUDE" ${ARGN})
    if(NOT FW_PROJECT OR NOT FW_BRIDGE)
        message(FATAL_ERROR "rcj_add_firmware_brain(${name}): PROJECT（実機のプロジェクト）と BRIDGE（つなぎ役）を書いてください")
    endif()
    get_filename_component(tree ${FW_PROJECT} ABSOLUTE BASE_DIR ${CMAKE_CURRENT_SOURCE_DIR})
    if(NOT IS_DIRECTORY ${tree}/src)
        message(FATAL_ERROR "rcj_add_firmware_brain(${name}): ${tree}/src がありません")
    endif()
    # IMU（BNO055）は代役があるので、実機用のライブラリはいつも外す
    set(skip ${FW_SKIP} Adafruit_BNO055 Adafruit_BusIO Adafruit_Unified_Sensor)
    rcj_firmware_sources(${tree} "${skip}" srcs incs)
    rcj_add_brain(${name} ${FW_BRIDGE} ${RCJ_SIM_DIR}/src/firmware/shim/shim.cpp ${srcs})
    set(own_incs)
    foreach(d ${FW_INCLUDE})
        get_filename_component(d ${d} ABSOLUTE BASE_DIR ${CMAKE_CURRENT_SOURCE_DIR})
        list(APPEND own_incs ${d})
    endforeach()
    target_include_directories(${name} BEFORE PRIVATE ${own_incs} ${RCJ_SIM_DIR}/src/firmware/shim)
    target_include_directories(${name} PRIVATE ${incs})
    # 実機のコードの警告は出さない（手を入れないため）。つなぎ役の警告もまとめて消える
    target_compile_options(${name} PRIVATE $<IF:$<CXX_COMPILER_ID:MSVC>,/w,-w>)
endfunction()
