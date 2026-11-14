# 嵌入式/桌面共用同一套 CMake。
# 界面优先找 Qt6（x86 笔记本），没有则用 Qt5（KickPi Ubuntu 20.04 上是 Qt 5.12）。
# IgH 头文件和 libethercat 在开发板上通常位于 /opt/etherlab；本机也可能在 /usr。
# lc402_gui 固定打开 LC402_TOUCH_UI：竖屏触控分页和吸底按钮栏。
# traj_planner_test / handwheel_test 不依赖 IgH，可在没有主站的机器上跑回归。
cmake_minimum_required(VERSION 3.16)
project(lc402_igh LANGUAGES C CXX)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTORCC ON)
set(CMAKE_AUTOUIC ON)

# 先静默探测 Qt6，找不到再强制要求 Qt5 Widgets。
set(LC402_QT_PACKAGE "")
find_package(Qt6 QUIET COMPONENTS Widgets)
if(Qt6_FOUND)
    set(LC402_QT_PACKAGE Qt6)
else()
    find_package(Qt5 REQUIRED COMPONENTS Widgets)
    set(LC402_QT_PACKAGE Qt5)
endif()

if(DEFINED IGH_INCLUDE AND NOT EXISTS "${IGH_INCLUDE}/ecrt.h")
    unset(IGH_INCLUDE CACHE)
endif()
find_path(IGH_INCLUDE NAMES ecrt.h
    PATHS /opt/etherlab/include /usr/include /usr/local/include
)
if(NOT IGH_INCLUDE)
    message(FATAL_ERROR "ecrt.h not found. Install libethercat / IgH headers.")
endif()

find_library(ETHERCAT_LIB NAMES ethercat
    PATHS /opt/etherlab/lib /usr/lib /usr/local/lib
)
if(NOT ETHERCAT_LIB)
    set(ETHERCAT_LIB ethercat)
endif()

add_library(cia402 STATIC src/cia402.c)
target_include_directories(cia402 PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)

add_executable(cia402_test src/cia402_test.c)
target_link_libraries(cia402_test PRIVATE cia402)

add_executable(pdo_parse_test src/pdo_parse_test.c src/pdo_parse.c)
target_include_directories(pdo_parse_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)

# 规划器是纯 C 静态库，周期进程和单测都链它。
add_library(traj_planner STATIC src/traj_planner.c)
target_include_directories(traj_planner PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)

add_executable(traj_planner_test src/traj_planner_test.c)
target_link_libraries(traj_planner_test PRIVATE traj_planner m)

# 虚拟手轮跟随器是纯 C 静态库，周期进程和单测都链它，不依赖 IgH。
add_library(handwheel STATIC src/handwheel.c)
target_include_directories(handwheel PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)

add_executable(handwheel_test src/handwheel_test.c)
target_link_libraries(handwheel_test PRIVATE handwheel m)

add_executable(lc402_rt src/rt_main.c src/bus_scan.c src/pdo_parse.c)
target_include_directories(lc402_rt PRIVATE ${IGH_INCLUDE} ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(lc402_rt PRIVATE cia402 traj_planner handwheel ${ETHERCAT_LIB} rt pthread m)
target_link_directories(lc402_rt PRIVATE /opt/etherlab/lib)

add_executable(lc402_gui
    src/main_gui.cpp
    src/MainWindow.cpp
    src/MainWindow.h
    src/HandwheelDial.cpp
    src/HandwheelDial.h
)
target_include_directories(lc402_gui PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/src
)
target_link_libraries(lc402_gui PRIVATE ${LC402_QT_PACKAGE}::Widgets cia402 rt)
# 触控竖屏布局（总线/伺服/规划/手轮/日志分页 + 吸底栏）。桌面联调若要并排窗口，去掉此宏再编。
target_compile_definitions(lc402_gui PRIVATE LC402_TOUCH_UI=1)

if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(cia402 PRIVATE -Wall -Wextra)
    target_compile_options(traj_planner PRIVATE -Wall -Wextra)
    target_compile_options(traj_planner_test PRIVATE -Wall -Wextra)
    target_compile_options(handwheel PRIVATE -Wall -Wextra)
    target_compile_options(handwheel_test PRIVATE -Wall -Wextra)
    target_compile_options(lc402_rt PRIVATE -Wall -Wextra)
    target_compile_options(cia402_test PRIVATE -Wall -Wextra)
    target_compile_options(pdo_parse_test PRIVATE -Wall -Wextra)
endif()
