cmake_minimum_required(VERSION 3.21)
project(lc402_igh LANGUAGES C CXX)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(NOT DEFINED CMAKE_PREFIX_PATH OR CMAKE_PREFIX_PATH STREQUAL "")
    if(EXISTS "/home/liumj/Qt/6.12.0/gcc_64/lib/cmake/Qt6/Qt6Config.cmake")
        list(PREPEND CMAKE_PREFIX_PATH "/home/liumj/Qt/6.12.0/gcc_64")
    else()
        list(PREPEND CMAKE_PREFIX_PATH "/home/linuxcnc/Qt/6.12.0/gcc_64")
    endif()
endif()

# libethercat-dev ships ecrt.h in /usr/include. Drop a stale cache entry
# that pointed at an EtherCAT tree this machine does not have.
if(DEFINED IGH_INCLUDE AND NOT EXISTS "${IGH_INCLUDE}/ecrt.h")
    unset(IGH_INCLUDE CACHE)
endif()
find_path(IGH_INCLUDE NAMES ecrt.h
    PATHS /usr/include /usr/local/include
)
if(NOT IGH_INCLUDE)
    message(FATAL_ERROR "ecrt.h not found. Install libethercat-dev.")
endif()

add_library(cia402 STATIC src/cia402.c)
target_include_directories(cia402 PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)

add_executable(cia402_test src/cia402_test.c)
target_link_libraries(cia402_test PRIVATE cia402)

add_executable(pdo_parse_test src/pdo_parse_test.c src/pdo_parse.c)
target_include_directories(pdo_parse_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)

add_executable(lc402_rt src/rt_main.c src/bus_scan.c src/pdo_parse.c)
target_include_directories(lc402_rt PRIVATE ${IGH_INCLUDE})
target_link_libraries(lc402_rt PRIVATE cia402 ethercat rt pthread)

find_package(Qt6 REQUIRED COMPONENTS Widgets)
qt_standard_project_setup()

add_executable(lc402_gui
    src/main_gui.cpp
    src/MainWindow.cpp
    src/MainWindow.h
)
target_include_directories(lc402_gui PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_link_libraries(lc402_gui PRIVATE Qt6::Widgets cia402)

if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(cia402 PRIVATE -Wall -Wextra)
    target_compile_options(lc402_rt PRIVATE -Wall -Wextra)
    target_compile_options(cia402_test PRIVATE -Wall -Wextra)
    target_compile_options(pdo_parse_test PRIVATE -Wall -Wextra)
endif()
