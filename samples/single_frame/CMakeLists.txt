cmake_minimum_required(VERSION 3.10)

project(TerraSDKSingleFrameSample LANGUAGES CXX)

# 默认假定示例位于 SDK 发布根目录的 samples/single_frame；用户可传入 -DTERRA_SDK_ROOT 覆盖。
set(TERRA_SDK_ROOT "${CMAKE_CURRENT_LIST_DIR}/../.." CACHE PATH "Terra SDK release directory")
option(TERRA_SDK_USE_STATIC_LIBRARY "Link TerraSDK::terra_static instead of the dynamic library" OFF)

# 发布包仅提供 Release 静态库；选择静态库时，单配置生成器固定使用 Release，
# 避免静态库与 Debug CRT 混用造成链接错误。
if(TERRA_SDK_USE_STATIC_LIBRARY AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(TerraSDK CONFIG REQUIRED
        PATHS "${TERRA_SDK_ROOT}/cmake"
        NO_DEFAULT_PATH)

add_executable(single_frame_spectrometer_example
        main.cpp
        SingleFrameSpectrometerExample.cpp
        SingleFrameSpectrometerExample.h)

if(TERRA_SDK_USE_STATIC_LIBRARY)
    if(NOT TARGET TerraSDK::terra_static)
        message(FATAL_ERROR "当前 SDK 发布包未包含 TerraSDK::terra_static。")
    endif()
    target_link_libraries(single_frame_spectrometer_example PRIVATE TerraSDK::terra_static)
else()
    target_link_libraries(single_frame_spectrometer_example PRIVATE TerraSDK::terra)
endif()

if(MSVC)
    target_compile_options(single_frame_spectrometer_example PRIVATE /utf-8)
endif()

if(WIN32 AND NOT TERRA_SDK_USE_STATIC_LIBRARY)
    # 动态库示例在构建后自动复制发布包中的 terra.dll，用户可直接运行示例程序。
    add_custom_command(TARGET single_frame_spectrometer_example POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E copy_if_different
                    "$<TARGET_FILE:TerraSDK::terra>"
                    "$<TARGET_FILE_DIR:single_frame_spectrometer_example>")
endif()
