# 実機のプログラム（examples/firmware/robot）を書き換えずに、rcj-sim の頭脳にするお手本。
# シミュレーターの画面の「差し込み」で、このフォルダ（sim）を選ぶと、ビルドして読み込む。
# 自分のチームで使うときは、このフォルダをコピーして、PROJECT を自分の実機のプロジェクトに、bridge.cpp を自分の基板に合わせる
cmake_minimum_required(VERSION 3.16)
project(firmware_example LANGUAGES C CXX)

# RCJ_SIM_DIR はシミュレーターが渡してくれる。自分でビルドするときは -DRCJ_SIM_DIR=<rcj-sim のフォルダ> を付ける
if(NOT RCJ_SIM_DIR)
    set(RCJ_SIM_DIR ${CMAKE_CURRENT_LIST_DIR}/../../..)
endif()
include(${RCJ_SIM_DIR}/cmake/RcjFirmware.cmake)

rcj_add_firmware_brain(firmware_example
    PROJECT ../robot        # 実機のプロジェクト（src/ と lib/ のあるフォルダ）
    BRIDGE bridge.cpp)      # この基板のつなぎ役
