# 差し込む頭脳のお手本。自分のチームの頭脳を作るときは、このフォルダをまるごとコピーして始めるとよい。
# シミュレーターの画面でこのフォルダを選ぶと、シミュレーターがビルドして読み込む。
cmake_minimum_required(VERSION 3.16)
project(example_brain LANGUAGES CXX)

# RCJ_SIM_DIR はシミュレーターが渡してくれる。自分でビルドするときは -DRCJ_SIM_DIR=<rcj-sim のフォルダ> を付ける
if(NOT RCJ_SIM_DIR)
    set(RCJ_SIM_DIR ${CMAKE_CURRENT_LIST_DIR}/../..)
endif()
include(${RCJ_SIM_DIR}/cmake/RcjBrain.cmake)

# 1 つ目が名前、そのあとが頭脳のソースファイル（いくつでも並べてよい）
rcj_add_brain(example_brain brain.cpp)
