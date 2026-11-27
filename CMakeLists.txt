cmake_minimum_required(VERSION 3.15)
project(MotionControllerCrane LANGUAGES C CXX)
set(TARGET_NAME "control")

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release)
endif()

# --- DynamixelSDK (shared with the parent Crane folder) ---
set(DXL_SDK_ROOT "${CMAKE_SOURCE_DIR}/../DynamixelSDK/c++" CACHE PATH "DynamixelSDK c++ folder")

# --- GUI: Dear ImGui 1.84 + ImPlot 0.10 + gl3w (copied from the reference) on GLFW ---
find_package(OpenGL REQUIRED)
if(NOT WIN32)
    find_package(glfw3 3.3 QUIET) # system package (libglfw3-dev), if installed
endif()
if(NOT TARGET glfw)
    include(FetchContent)
    set(GLFW_BUILD_DOCS OFF CACHE BOOL "" FORCE)
    set(GLFW_BUILD_TESTS OFF CACHE BOOL "" FORCE)
    set(GLFW_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
    set(GLFW_INSTALL OFF CACHE BOOL "" FORCE)
    set(GLFW_BUILD_WAYLAND OFF CACHE BOOL "" FORCE)
    FetchContent_Declare(glfw
        URL https://github.com/glfw/glfw/releases/download/3.4/glfw-3.4.zip
        DOWNLOAD_EXTRACT_TIMESTAMP TRUE)
    FetchContent_MakeAvailable(glfw)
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
target_link_libraries(${TARGET_NAME} PRIVATE GUI)

# GUI without the robot (no serial port): cmake --build build --target gui_test
add_executable(gui_test src/gui_test.cc src/gui.cc src/arm_config.cc)
target_include_directories(gui_test PRIVATE inc)
target_compile_definitions(gui_test PRIVATE _USE_MATH_DEFINES MC_CONFIG_DIR="${CMAKE_SOURCE_DIR}/config")
target_link_libraries(gui_test PRIVATE GUI)
if(WIN32)
    target_compile_definitions(gui_test PRIVATE NOMINMAX)
endif()

if(WIN32)
    # Windows: link the prebuilt SDK DLL.
    set(DXL_SDK_LIB "${DXL_SDK_ROOT}/build/win64/output/dxl_x64_cpp.lib")
    set(DXL_SDK_DLL "${DXL_SDK_ROOT}/build/win64/output/dxl_x64_cpp.dll")

    target_include_directories(${TARGET_NAME} PRIVATE "${DXL_SDK_ROOT}/include/dynamixel_sdk")
    target_compile_definitions(${TARGET_NAME} PRIVATE NOMINMAX)
    # winmm: timeBeginPeriod/timeEndPeriod for 1 ms timer resolution
    target_link_libraries(${TARGET_NAME} PRIVATE ${DXL_SDK_LIB} winmm)

    add_custom_command(TARGET ${TARGET_NAME} POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
            "${DXL_SDK_DLL}"
            "$<TARGET_FILE_DIR:${TARGET_NAME}>"
        COMMENT "Copying dxl_x64_cpp.dll next to ${TARGET_NAME}.exe"
    )
else()
    # Linux: build the SDK core from source as a static library, so no
    # separate `make install` of the SDK is needed.
    set(DXL_SRC "${DXL_SDK_ROOT}/src/dynamixel_sdk")
    add_library(dxl_sdk STATIC
        ${DXL_SRC}/group_bulk_read.cpp
        ${DXL_SRC}/group_bulk_write.cpp
        ${DXL_SRC}/group_fast_bulk_read.cpp
        ${DXL_SRC}/group_fast_sync_read.cpp
        ${DXL_SRC}/group_handler.cpp
        ${DXL_SRC}/group_sync_read.cpp
        ${DXL_SRC}/group_sync_write.cpp
        ${DXL_SRC}/packet_handler.cpp
        ${DXL_SRC}/port_handler.cpp
        ${DXL_SRC}/port_handler_linux.cpp
        ${DXL_SRC}/protocol1_packet_handler.cpp
        ${DXL_SRC}/protocol2_packet_handler.cpp
    )
    target_include_directories(dxl_sdk PUBLIC
        "${DXL_SDK_ROOT}/include/dynamixel_sdk"
        "${DXL_SDK_ROOT}/include")
    target_compile_definitions(dxl_sdk PRIVATE LINUX _GNU_SOURCE)

    find_package(Threads REQUIRED)
    target_compile_options(${TARGET_NAME} PRIVATE -Wall -Wextra)
    target_link_libraries(${TARGET_NAME} PRIVATE dxl_sdk Threads::Threads rt)
endif()
