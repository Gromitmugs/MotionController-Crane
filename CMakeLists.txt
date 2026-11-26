cmake_minimum_required(VERSION 3.15)
project(MotionControllerCrane LANGUAGES CXX)
set(TARGET_NAME "control")

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# --- Already-built DynamixelSDK (shared with the parent Crane folder) ---
set(DXL_SDK_ROOT "${CMAKE_SOURCE_DIR}/../DynamixelSDK/c++" CACHE PATH "DynamixelSDK c++ folder")
set(DXL_SDK_INCLUDE "${DXL_SDK_ROOT}/include/dynamixel_sdk")
set(DXL_SDK_LIB "${DXL_SDK_ROOT}/build/win64/output/dxl_x64_cpp.lib")
set(DXL_SDK_DLL "${DXL_SDK_ROOT}/build/win64/output/dxl_x64_cpp.dll")

add_executable(${TARGET_NAME}
    src/main.cc
    src/system_controller.cc
    src/controller.cc
    src/dynamixel_io.cc
)

target_include_directories(${TARGET_NAME} PRIVATE inc ${DXL_SDK_INCLUDE})
target_link_libraries(${TARGET_NAME} PRIVATE ${DXL_SDK_LIB})
target_compile_definitions(${TARGET_NAME} PRIVATE _USE_MATH_DEFINES NOMINMAX)

if(WIN32)
    # timeBeginPeriod/timeEndPeriod for 1 ms timer resolution
    target_link_libraries(${TARGET_NAME} PRIVATE winmm)
endif()

add_custom_command(TARGET ${TARGET_NAME} POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
        "${DXL_SDK_DLL}"
        "$<TARGET_FILE_DIR:${TARGET_NAME}>"
    COMMENT "Copying dxl_x64_cpp.dll next to ${TARGET_NAME}.exe"
)
