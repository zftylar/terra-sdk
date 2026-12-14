cmake_minimum_required(VERSION 3.10)

project(TerraSDKSerialLaserSample LANGUAGES CXX)

# 默认假定示例位于 SDK 发布根目录的 samples/laser；用户可传入 -DTERRA_SDK_ROOT 覆盖。
set(TERRA_SDK_ROOT "${CMAKE_CURRENT_LIST_DIR}/../.." CACHE PATH "Terra SDK release directory")
option(TERRA_SDK_USE_STATIC_LIBRARY "Link TerraSDK::terra_static instead of the dynamic library" OFF)

if(TERRA_SDK_USE_STATIC_LIBRARY AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(TerraSDK CONFIG REQUIRED
        PATHS "${TERRA_SDK_ROOT}/cmake"
        NO_DEFAULT_PATH)

add_executable(serial_laser_example main.cpp)

if(TERRA_SDK_USE_STATIC_LIBRARY)
    if(NOT TARGET TerraSDK::terra_static)
        message(FATAL_ERROR "当前 SDK 发布包未包含 TerraSDK::terra_static。")
    endif()
    target_link_libraries(serial_laser_example PRIVATE TerraSDK::terra_static)
else()
    target_link_libraries(serial_laser_example PRIVATE TerraSDK::terra)
endif()

if(MSVC)
    target_compile_options(serial_laser_example PRIVATE /utf-8)
endif()

if(WIN32 AND NOT TERRA_SDK_USE_STATIC_LIBRARY)
    add_custom_command(TARGET serial_laser_example POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E copy_if_different
                    "$<TARGET_FILE:TerraSDK::terra>"
                    "$<TARGET_FILE_DIR:serial_laser_example>")
endif()
