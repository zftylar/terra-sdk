cmake_minimum_required(VERSION 3.10)

# 重要：添加 C 语言支持
project(TerraSDK VERSION 1.1.0 LANGUAGES C CXX)

# Windows 的 MSVC 使用 /utf-8；GCC/Clang 使用对应的源文件编码选项。
if(MSVC)
    add_compile_options(/utf-8)
else()
    add_compile_options(-finput-charset=UTF-8)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
# Linux 动态库链接静态依赖时，要求所有目标文件使用位置无关代码。
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

option(TERRA_BUILD_TESTS    "Build unit tests"        ON)
option(TERRA_BUILD_SAMPLES "Build SDK user samples"   OFF)
option(TERRA_BUILD_EXAMPLES "Build SDK user samples (legacy option)" OFF)
option(TERRA_SHARED_LIBS "Build Terra as shared libraries (DLL)" ON)
option(TERRA_BUILD_STATIC_LIBRARY "Build the additional static Terra library" OFF)
option(TERRA_BUILD_CPP_FACADE "Build C++ facade"      ON)

# package_sdk 会覆盖为此目录并生成 Release ZIP；普通构建不产生发布文件。
set(TERRA_PACKAGE_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/dist" CACHE PATH "SDK ZIP output directory")

# ============================================================
#  GTest 配置 - 使用工程内的离线依赖包
# ============================================================

if(TERRA_BUILD_TESTS)
    include(FetchContent)
    
    FetchContent_Declare(
        googletest
        URL "${CMAKE_SOURCE_DIR}/libs/googletest-1.14.0.zip"
    )

    set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
    set(INSTALL_GTEST OFF CACHE BOOL "" FORCE)

    FetchContent_MakeAvailable(googletest)
endif()

# 自动生成导出宏
include(GenerateExportHeader)

# 固定使用 libs/spdlog 中的 v1.14.1，作为 SDK 内部日志依赖，
# 不构建其示例、测试和安装目标。
set(SPDLOG_BUILD_EXAMPLE OFF CACHE BOOL "" FORCE)
set(SPDLOG_BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(SPDLOG_BUILD_BENCH OFF CACHE BOOL "" FORCE)
set(SPDLOG_INSTALL OFF CACHE BOOL "" FORCE)
add_subdirectory(libs/spdlog EXCLUDE_FROM_ALL)

# ============================================================
#  子目录
# ============================================================

add_subdirectory(src)

if(TERRA_BUILD_TESTS)
    enable_testing()
    add_subdirectory(tests)
endif()

if(TERRA_BUILD_SAMPLES OR TERRA_BUILD_EXAMPLES)
    add_subdirectory(samples)
endif()

# ============================================================
#  安装规则
# ============================================================

include(CMakePackageConfigHelpers)

execute_process(
        COMMAND git rev-parse --short HEAD
        WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}"
        OUTPUT_VARIABLE TERRA_GIT_REVISION
        OUTPUT_STRIP_TRAILING_WHITESPACE
        ERROR_QUIET)
if(TERRA_GIT_REVISION STREQUAL "")
    set(TERRA_GIT_REVISION "unknown")
endif()
string(TIMESTAMP TERRA_BUILD_TIMESTAMP "%Y-%m-%dT%H:%M:%SZ" UTC)
configure_file(
        "${CMAKE_SOURCE_DIR}/cmake/VERSION.txt.in"
        "${CMAKE_CURRENT_BINARY_DIR}/VERSION.txt"
        @ONLY)

install(DIRECTORY include/terra DESTINATION include)
install(TARGETS terra
        EXPORT TerraSDKTargets
        LIBRARY DESTINATION lib
        ARCHIVE DESTINATION lib
        RUNTIME DESTINATION bin)

if(TARGET terra_static)
    install(TARGETS terra_static
            ARCHIVE DESTINATION lib)
endif()

if(TARGET spdlog)
    install(TARGETS spdlog
            ARCHIVE DESTINATION lib)
endif()

if(WIN32)
    install(FILES "${CMAKE_SOURCE_DIR}/libs/libusb-1.0.lib"
            DESTINATION lib)
endif()

if(MSVC)
    install(FILES "$<TARGET_PDB_FILE:terra>"
            DESTINATION bin
            OPTIONAL)
endif()

if(MSVC)
    # SDK动态库使用Release CRT，随发布包提供app-local运行库。
    set(CMAKE_INSTALL_SYSTEM_RUNTIME_DESTINATION bin)
    set(CMAKE_INSTALL_DEBUG_LIBRARIES FALSE)
    include(InstallRequiredSystemLibraries)
endif()

install(DIRECTORY doc/ DESTINATION docs)
install(FILES RELEASE_NOTES.md DESTINATION .)
install(FILES "${CMAKE_CURRENT_BINARY_DIR}/VERSION.txt" DESTINATION .)
install(FILES samples/README.md DESTINATION samples)
install(DIRECTORY samples/single_frame/
        DESTINATION samples/single_frame
        FILES_MATCHING
        PATTERN "*.cpp"
        PATTERN "*.h"
        PATTERN "CMakeLists.txt")
install(DIRECTORY samples/laser/
        DESTINATION samples/laser
        FILES_MATCHING
        PATTERN "*.cpp"
        PATTERN "*.h"
        PATTERN "CMakeLists.txt")
install(DIRECTORY samples/multi_frame/
        DESTINATION samples/multi_frame
        FILES_MATCHING
        PATTERN "*.cpp"
        PATTERN "*.h"
        PATTERN "CMakeLists.txt")
install(FILES libs/spdlog/LICENSE
        DESTINATION licenses
        RENAME spdlog-LICENSE.txt)
install(FILES libs/spdlog/include/spdlog/fmt/bundled/fmt.license.rst
        DESTINATION licenses
        RENAME fmt-LICENSE.txt)

configure_package_config_file(
        "${CMAKE_SOURCE_DIR}/cmake/TerraSDKConfig.cmake.in"
        "${CMAKE_CURRENT_BINARY_DIR}/TerraSDKConfig.cmake"
        INSTALL_DESTINATION cmake)
write_basic_package_version_file(
        "${CMAKE_CURRENT_BINARY_DIR}/TerraSDKConfigVersion.cmake"
        VERSION "${PROJECT_VERSION}"
        COMPATIBILITY SameMajorVersion)
install(EXPORT TerraSDKTargets
        FILE TerraSDKTargets.cmake
        NAMESPACE TerraSDK::
        DESTINATION cmake)
install(FILES
        "${CMAKE_CURRENT_BINARY_DIR}/TerraSDKConfig.cmake"
        "${CMAKE_CURRENT_BINARY_DIR}/TerraSDKConfigVersion.cmake"
        DESTINATION cmake)
install(FILES cmake/README.md DESTINATION cmake)

set(CPACK_GENERATOR "ZIP")
set(CPACK_PACKAGE_NAME "TerraSDK")
set(CPACK_PACKAGE_VENDOR "Terra")
set(CPACK_PACKAGE_VERSION "${PROJECT_VERSION}")
# 发布包名称与实际构建平台、处理器架构保持一致。
string(TOLOWER "${CMAKE_SYSTEM_NAME}" TERRA_PACKAGE_SYSTEM_NAME)
string(TOLOWER "${CMAKE_SYSTEM_PROCESSOR}" TERRA_PACKAGE_PROCESSOR)
if(WIN32 AND CMAKE_SIZEOF_VOID_P EQUAL 8 AND TERRA_PACKAGE_PROCESSOR MATCHES "^(amd64|x86_64|x64)$")
    set(CPACK_PACKAGE_FILE_NAME "TerraSDK-${PROJECT_VERSION}-win-x64")
else()
    set(CPACK_PACKAGE_FILE_NAME "TerraSDK-${PROJECT_VERSION}-${TERRA_PACKAGE_SYSTEM_NAME}-${CMAKE_SYSTEM_PROCESSOR}")
endif()
set(CPACK_PACKAGE_DIRECTORY "${TERRA_PACKAGE_OUTPUT_DIRECTORY}")
set(CPACK_INCLUDE_TOPLEVEL_DIRECTORY ON)
include(CPack)

# 一条命令构建独立 Release 子目录并调用 CPack：
# cmake --build build --target package_sdk
add_custom_target(package_sdk
        COMMAND ${CMAKE_COMMAND}
                -DSOURCE_DIR="${CMAKE_SOURCE_DIR}"
                -DBINARY_DIR="${CMAKE_BINARY_DIR}/package-sdk-release"
                -DOUTPUT_DIR="${CMAKE_SOURCE_DIR}/dist"
                -DGENERATOR_NAME="${CMAKE_GENERATOR}"
                -DPOINTER_SIZE="${CMAKE_SIZEOF_VOID_P}"
                -DPROJECT_VERSION="${PROJECT_VERSION}"
                -P "${CMAKE_SOURCE_DIR}/cmake/PackageSdk.cmake"
        USES_TERMINAL
        COMMENT "生成 Terra SDK Release ZIP 发布包")

# 生成与 Linux 架构无关的源码发布包；用户可在目标 Linux 设备上原生编译。
add_custom_target(package_linux_source_sdk
        COMMAND ${CMAKE_COMMAND}
                -DSOURCE_DIR="${CMAKE_SOURCE_DIR}"
                -DBINARY_DIR="${CMAKE_BINARY_DIR}/package-linux-source"
                -DOUTPUT_DIR="${CMAKE_SOURCE_DIR}/dist"
                -DPROJECT_VERSION="${PROJECT_VERSION}"
                -P "${CMAKE_SOURCE_DIR}/cmake/PackageLinuxSourceSdk.cmake"
        USES_TERMINAL
        COMMENT "生成 Terra SDK Linux 源码 ZIP 发布包")
