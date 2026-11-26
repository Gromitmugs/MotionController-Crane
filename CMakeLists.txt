cmake_minimum_required(VERSION 3.15)
project(MotionControllerCrane LANGUAGES CXX)
set(TARGET_NAME "control")

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release)
endif()

# --- DynamixelSDK (shared with the parent Crane folder) ---
set(DXL_SDK_ROOT "${CMAKE_SOURCE_DIR}/../DynamixelSDK/c++" CACHE PATH "DynamixelSDK c++ folder")

add_executable(${TARGET_NAME}
    src/main.cc
    src/system_controller.cc
    src/controller.cc
    src/dynamixel_io.cc
    src/platform.cc
)
target_include_directories(${TARGET_NAME} PRIVATE inc)
target_compile_definitions(${TARGET_NAME} PRIVATE _USE_MATH_DEFINES)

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
