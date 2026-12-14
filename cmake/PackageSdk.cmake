if(NOT DEFINED SOURCE_DIR OR NOT DEFINED BINARY_DIR OR NOT DEFINED OUTPUT_DIR OR NOT DEFINED POINTER_SIZE)
    message(FATAL_ERROR "SOURCE_DIR、BINARY_DIR、OUTPUT_DIR 和 POINTER_SIZE 均为必填参数。")
endif()

if(NOT WIN32)
    message(FATAL_ERROR "package_sdk 当前仅支持生成 Windows x64 发布包。")
endif()

# CLion 的 CMake 进程可能只找到 cl.exe，而没有继承 MSVC 的 INCLUDE、LIB 和 PATH。
# 独立 Release 构建前通过 vswhere 定位 vcvars64.bat，确保 Ninja 子进程获得完整编译环境。
set(msvc_environment_script "")
if(NOT DEFINED ENV{INCLUDE} OR "$ENV{INCLUDE}" STREQUAL "")
    # CMake 变量语法无法直接读取 ProgramFiles(x86)，由 ProgramFiles 推导其标准位置。
    set(program_files_x86_path "$ENV{ProgramFiles}/../Program Files (x86)")
    set(vswhere_candidates
            "${program_files_x86_path}/Microsoft Visual Studio/Installer/vswhere.exe"
            "$ENV{ProgramW6432}/Microsoft Visual Studio/Installer/vswhere.exe")

    foreach(vswhere_path IN LISTS vswhere_candidates)
        if(EXISTS "${vswhere_path}")
            execute_process(
                    COMMAND "${vswhere_path}"
                    -latest
                    -products *
                    -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64
                    -property installationPath
                    OUTPUT_VARIABLE visual_studio_root
                    OUTPUT_STRIP_TRAILING_WHITESPACE)
            if(NOT visual_studio_root STREQUAL "")
                set(candidate_environment_script
                        "${visual_studio_root}/VC/Auxiliary/Build/vcvars64.bat")
                if(EXISTS "${candidate_environment_script}")
                    set(msvc_environment_script "${candidate_environment_script}")
                    break()
                endif()
            endif()
        endif()
    endforeach()

    if(msvc_environment_script STREQUAL "")
        message(FATAL_ERROR
                "未找到 MSVC x64 开发环境。请从 Visual Studio x64 Native Tools 命令提示符运行，或安装 MSVC C++ x64 工具集。")
    endif()
endif()

# 在可选的 MSVC 开发环境中执行命令。将命令参数逐个传给 cmd.exe，避免手工拼接时产生转义引号。
function(execute_package_command)
    set(command_arguments ${ARGN})
    if(msvc_environment_script STREQUAL "")
        execute_process(COMMAND ${command_arguments} RESULT_VARIABLE package_command_result)
    else()
        execute_process(
                COMMAND cmd.exe /d /c call "${msvc_environment_script}" && ${command_arguments}
                RESULT_VARIABLE package_command_result)
    endif()
    set(package_command_result "${package_command_result}" PARENT_SCOPE)
endfunction()

file(MAKE_DIRECTORY "${OUTPUT_DIR}")

# Release 目录可能保存了未初始化 MSVC 环境时生成的编译器缓存。
# 每次发布都使用独立的全新目录，保证 CMake 发现的 cl.exe 与 vcvars64.bat 设置的 STL/INCLUDE 属于同一工具集。
get_filename_component(source_directory_absolute "${SOURCE_DIR}" ABSOLUTE)
get_filename_component(release_build_directory_absolute "${BINARY_DIR}" ABSOLUTE)
if(release_build_directory_absolute STREQUAL source_directory_absolute)
    message(FATAL_ERROR "Release 发布构建目录不能与源码目录相同。")
endif()
file(REMOVE_RECURSE "${release_build_directory_absolute}")

# 使用独立的 Release 构建目录，避免当前开发目录的 Debug 选项、测试和临时产物进入发布包。
set(configure_command
        "${CMAKE_COMMAND}"
        -S "${SOURCE_DIR}"
        -B "${BINARY_DIR}"
        -DCMAKE_BUILD_TYPE=Release
        -DTERRA_BUILD_TESTS=OFF
        -DTERRA_BUILD_SAMPLES=OFF
        -DTERRA_SHARED_LIBS=ON
        -DTERRA_BUILD_STATIC_LIBRARY=ON
        "-DTERRA_PACKAGE_OUTPUT_DIRECTORY:PATH=${OUTPUT_DIR}")

if(DEFINED GENERATOR_NAME AND NOT GENERATOR_NAME STREQUAL "")
    list(APPEND configure_command -G "${GENERATOR_NAME}")
endif()

execute_package_command(${configure_command})
set(configure_result "${package_command_result}")
if(NOT configure_result EQUAL 0)
    message(FATAL_ERROR "Release 发布构建配置失败，退出码：${configure_result}。")
endif()

if(NOT POINTER_SIZE EQUAL 8)
    message(FATAL_ERROR "package_sdk 只能在 x64 编译环境中运行，当前构建不是 64 位。")
endif()

execute_package_command("${CMAKE_COMMAND}" --build "${BINARY_DIR}" --target package --config Release)
set(build_result "${package_command_result}")
if(NOT build_result EQUAL 0)
    message(FATAL_ERROR "Release 发布包生成失败，退出码：${build_result}。")
endif()

message(STATUS "SDK 发布包已生成：${OUTPUT_DIR}/TerraSDK-${PROJECT_VERSION}-win-x64.zip")
