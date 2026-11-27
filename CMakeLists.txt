cmake_minimum_required(VERSION 3.15)
project(MotionControllerCrane LANGUAGES C CXX)
set(TARGET_NAME "control")

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release)
endif()

# Everything this project needs is vendored under lib/ -- nothing is read from
# outside this repository and nothing is downloaded at configure time.

# --- DynamixelSDK 4.0.5 (lib/DynamixelSDK, Apache-2.0), built from source on every OS ---
set(DXL_DIR "${CMAKE_SOURCE_DIR}/lib/DynamixelSDK")
set(DXL_SRC "${DXL_DIR}/src/dynamixel_sdk")
set(DXL_SOURCES
    ${DXL_SRC}/group_bulk_read.cpp
    ${DXL_SRC}/group_bulk_write.cpp
    ${DXL_SRC}/group_fast_bulk_read.cpp
    ${DXL_SRC}/group_fast_sync_read.cpp
    ${DXL_SRC}/group_handler.cpp
    ${DXL_SRC}/group_sync_read.cpp
    ${DXL_SRC}/group_sync_write.cpp
    ${DXL_SRC}/packet_handler.cpp
    ${DXL_SRC}/port_handler.cpp
    ${DXL_SRC}/protocol1_packet_handler.cpp
    ${DXL_SRC}/protocol2_packet_handler.cpp
)
if(WIN32)
    list(APPEND DXL_SOURCES ${DXL_SRC}/port_handler_windows.cpp)
else()
    list(APPEND DXL_SOURCES ${DXL_SRC}/port_handler_linux.cpp)
endif()
add_library(dxl_sdk STATIC ${DXL_SOURCES})
target_include_directories(dxl_sdk PUBLIC "${DXL_DIR}/include/dynamixel_sdk" "${DXL_DIR}/include")
if(WIN32)
    # The SDK headers mark classes dllimport unless WINDLLEXPORT is set; with a static
    # library, setting it for the library and its users links the symbols directly.
    target_compile_definitions(dxl_sdk PUBLIC WINDLLEXPORT PRIVATE _CRT_SECURE_NO_WARNINGS)
else()
    target_compile_definitions(dxl_sdk PRIVATE LINUX _GNU_SOURCE)
endif()

# --- GUI: Dear ImGui 1.84 + ImPlot 0.10 + gl3w (lib/imgui) on GLFW 3.4 (lib/glfw) ---
find_package(OpenGL REQUIRED)
if(NOT WIN32)
    find_package(glfw3 3.3 QUIET) # prefer the system package (libglfw3-dev) on Linux
endif()
if(NOT TARGET glfw)
    set(GLFW_BUILD_DOCS OFF CACHE BOOL "" FORCE)
    set(GLFW_BUILD_TESTS OFF CACHE BOOL "" FORCE)
    set(GLFW_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
    set(GLFW_INSTALL OFF CACHE BOOL "" FORCE)
    set(GLFW_BUILD_WAYLAND OFF CACHE BOOL "" FORCE)
    add_subdirectory(lib/glfw EXCLUDE_FROM_ALL)
endif()

set(IMGUI_DIR "${CMAKE_SOURCE_DIR}/lib/imgui")
add_library(GUI STATIC
    ${IMGUI_DIR}/GL/gl3w.c
    ${IMGUI_DIR}/imgui.cpp
    ${IMGUI_DIR}/imgui_demo.cpp
    ${IMGUI_DIR}/imgui_draw.cpp
    ${IMGUI_DIR}/imgui_tables.cpp
    ${IMGUI_DIR}/imgui_widgets.cpp
    ${IMGUI_DIR}/imgui_impl_glfw.cpp
    ${IMGUI_DIR}/imgui_impl_opengl3.cpp
    ${IMGUI_DIR}/implot.cpp
    ${IMGUI_DIR}/implot_demo.cpp
    ${IMGUI_DIR}/implot_items.cpp
)
target_include_directories(GUI PUBLIC ${IMGUI_DIR})
target_link_libraries(GUI PUBLIC glfw OpenGL::GL ${CMAKE_DL_LIBS})

# --- controller ---
add_executable(${TARGET_NAME}
    src/main.cc
    src/system_controller.cc
    src/controller.cc
    src/dynamixel_io.cc
    src/platform.cc
    src/gui.cc
    src/telemetry.cc
    src/arm_config.cc
)
target_include_directories(${TARGET_NAME} PRIVATE inc)
target_compile_definitions(${TARGET_NAME} PRIVATE _USE_MATH_DEFINES
    MC_CONFIG_DIR="${CMAKE_SOURCE_DIR}/config"
    MC_PROJECT_DIR="${CMAKE_SOURCE_DIR}")
target_link_libraries(${TARGET_NAME} PRIVATE GUI dxl_sdk)

# GUI without the robot (no serial port): cmake --build build --target gui_test
add_executable(gui_test src/gui_test.cc src/gui.cc src/arm_config.cc)
target_include_directories(gui_test PRIVATE inc)
target_compile_definitions(gui_test PRIVATE _USE_MATH_DEFINES MC_CONFIG_DIR="${CMAKE_SOURCE_DIR}/config")
target_link_libraries(gui_test PRIVATE GUI)

if(WIN32)
    target_compile_definitions(${TARGET_NAME} PRIVATE NOMINMAX)
    target_compile_definitions(gui_test PRIVATE NOMINMAX)
    # winmm: timeBeginPeriod/timeEndPeriod for 1 ms timer resolution
    target_link_libraries(${TARGET_NAME} PRIVATE winmm)
else()
    find_package(Threads REQUIRED)
    target_compile_options(${TARGET_NAME} PRIVATE -Wall -Wextra)
    target_link_libraries(${TARGET_NAME} PRIVATE Threads::Threads rt)
endif()
