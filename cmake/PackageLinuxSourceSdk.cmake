# 生成 Linux 源码 SDK 发布包。
# 此脚本不编译目标库，因此可在 Windows、WSL 或任意 Linux 主机执行。

if(NOT DEFINED SOURCE_DIR OR NOT DEFINED BINARY_DIR OR NOT DEFINED OUTPUT_DIR OR NOT DEFINED PROJECT_VERSION)
    message(FATAL_ERROR "SOURCE_DIR、BINARY_DIR、OUTPUT_DIR 和 PROJECT_VERSION 均为必填参数。")
endif()

get_filename_component(source_directory_absolute "${SOURCE_DIR}" ABSOLUTE)
get_filename_component(package_build_directory "${BINARY_DIR}" ABSOLUTE)
get_filename_component(output_directory_absolute "${OUTPUT_DIR}" ABSOLUTE)

if(package_build_directory STREQUAL source_directory_absolute)
    message(FATAL_ERROR "Linux 源码发布临时目录不能与源码目录相同。")
endif()

set(package_name "TerraSDK-${PROJECT_VERSION}-linux-source")
set(package_stage_root "${package_build_directory}/stage")
set(package_stage_directory "${package_stage_root}/${package_name}")
set(package_archive "${output_directory_absolute}/${package_name}.zip")

# 临时目录与 ZIP 均位于明确的发布输出目录，重复执行时可安全覆盖旧产物。
file(REMOVE_RECURSE "${package_build_directory}")
file(MAKE_DIRECTORY "${package_stage_directory}")
file(MAKE_DIRECTORY "${output_directory_absolute}")
file(REMOVE "${package_archive}")

# Windows Explorer、杀毒软件或文件预览可能短暂占用旧 ZIP。无法删除时生成带时间戳的新包，
# 保证一键发布不会因旧产物被读取而失败。
if(EXISTS "${package_archive}")
    string(TIMESTAMP package_timestamp "%Y%m%d%H%M%S" UTC)
    set(package_archive "${output_directory_absolute}/${package_name}-${package_timestamp}.zip")
    message(WARNING "旧发布包正在使用，改为生成：${package_archive}")
endif()

# 根目录中的构建与发布说明文件。
foreach(package_file IN ITEMS CMakeLists.txt RELEASE_NOTES.md)
    if(EXISTS "${source_directory_absolute}/${package_file}")
        file(COPY "${source_directory_absolute}/${package_file}" DESTINATION "${package_stage_directory}")
    endif()
endforeach()

# SDK 源码、公开头文件、构建脚本、文档、测试和示例。
foreach(package_directory IN ITEMS include src cmake doc tests udev scripts)
    if(EXISTS "${source_directory_absolute}/${package_directory}")
        file(COPY "${source_directory_absolute}/${package_directory}" DESTINATION "${package_stage_directory}" PATTERN "__pycache__" EXCLUDE)
    endif()
endforeach()

# SDK 编译所需的内置 spdlog 与离线 GTest 压缩包；不携带 Windows 的 libusb 二进制库。
file(MAKE_DIRECTORY "${package_stage_directory}/libs")
# 部分驱动直接包含内置 libusb 头文件，Linux 源码编译也需要此目录。
file(COPY "${source_directory_absolute}/libs/include" DESTINATION "${package_stage_directory}/libs")
if(EXISTS "${source_directory_absolute}/libs/spdlog")
    file(COPY "${source_directory_absolute}/libs/spdlog" DESTINATION "${package_stage_directory}/libs")
endif()
if(EXISTS "${source_directory_absolute}/libs/googletest-1.14.0.zip")
    file(COPY "${source_directory_absolute}/libs/googletest-1.14.0.zip" DESTINATION "${package_stage_directory}/libs")
endif()

# 仅保留可独立构建的示例源码，避免携带 Windows 生成的 samples/sdk 二进制文件。
file(MAKE_DIRECTORY "${package_stage_directory}/samples")
foreach(sample_file IN ITEMS README.md)
    if(EXISTS "${source_directory_absolute}/samples/${sample_file}")
        file(COPY "${source_directory_absolute}/samples/${sample_file}" DESTINATION "${package_stage_directory}/samples")
    endif()
endforeach()
foreach(sample_directory IN ITEMS single_frame multi_frame laser)
    if(EXISTS "${source_directory_absolute}/samples/${sample_directory}")
        file(COPY "${source_directory_absolute}/samples/${sample_directory}" DESTINATION "${package_stage_directory}/samples")
    endif()
endforeach()

execute_process(
        COMMAND "${CMAKE_COMMAND}" -E tar cf "${package_archive}" --format=zip "${package_name}"
        WORKING_DIRECTORY "${package_stage_root}"
        RESULT_VARIABLE archive_result)
if(NOT archive_result EQUAL 0)
    message(FATAL_ERROR "Linux 源码 SDK ZIP 生成失败，退出码：${archive_result}。")
endif()

message(STATUS "Linux 源码 SDK 发布包已生成：${package_archive}")
