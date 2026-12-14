cmake_minimum_required(VERSION 3.16)

# 构建目录中的 SDK 发布副本：示例只能通过此目录中的头文件和导入库调用 SDK，
# 不允许引用 src 下的驱动、传输或其他内部实现。
set(TERRA_SAMPLE_SDK_DIR "${CMAKE_CURRENT_BINARY_DIR}/sdk")
set(TERRA_SAMPLE_SDK_INCLUDE_DIR "${TERRA_SAMPLE_SDK_DIR}/include")
set(TERRA_SAMPLE_SDK_LIBRARY_DIR "${TERRA_SAMPLE_SDK_DIR}/lib")
set(TERRA_SAMPLE_SDK_RUNTIME_DIR "${TERRA_SAMPLE_SDK_DIR}/bin")

# IMPORTED 目标在 CMake 生成阶段要求头文件目录已存在。这里只创建目录，
# 具体发布文件仍在 package_sample_sdk 目标执行时生成。
file(MAKE_DIRECTORY "${TERRA_SAMPLE_SDK_INCLUDE_DIR}")
file(MAKE_DIRECTORY "${TERRA_SAMPLE_SDK_LIBRARY_DIR}")
file(MAKE_DIRECTORY "${TERRA_SAMPLE_SDK_RUNTIME_DIR}")

# 公开头文件变更后重新生成 SDK 发布目录，确保示例不会继续使用旧头文件。
file(GLOB TERRA_SAMPLE_PUBLIC_HEADERS CONFIGURE_DEPENDS
    "${CMAKE_SOURCE_DIR}/include/terra/*"
)

# 在编译示例前，从当前构建产物生成一份发布形态 SDK。OUTPUT 使 Ninja 知道
# terra.lib/terra.dll 可由此规则生成，导入库可作为示例的链接输入。
add_custom_command(
    OUTPUT
        "${TERRA_SAMPLE_SDK_LIBRARY_DIR}/terra.lib"
        "${TERRA_SAMPLE_SDK_RUNTIME_DIR}/terra.dll"
    COMMAND ${CMAKE_COMMAND} -E make_directory "${TERRA_SAMPLE_SDK_INCLUDE_DIR}"
    COMMAND ${CMAKE_COMMAND} -E make_directory "${TERRA_SAMPLE_SDK_LIBRARY_DIR}"
    COMMAND ${CMAKE_COMMAND} -E make_directory "${TERRA_SAMPLE_SDK_RUNTIME_DIR}"
    COMMAND ${CMAKE_COMMAND} -E copy_directory
        "${CMAKE_SOURCE_DIR}/include/terra"
        "${TERRA_SAMPLE_SDK_INCLUDE_DIR}/terra"
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
        "$<TARGET_LINKER_FILE:terra>"
        "${TERRA_SAMPLE_SDK_LIBRARY_DIR}"
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
        "$<TARGET_FILE:terra>"
        "${TERRA_SAMPLE_SDK_RUNTIME_DIR}"
    DEPENDS terra ${TERRA_SAMPLE_PUBLIC_HEADERS}
    COMMENT "发布 Terra SDK 到构建目录的 samples/sdk"
)

add_custom_target(package_sample_sdk DEPENDS
    "${TERRA_SAMPLE_SDK_LIBRARY_DIR}/terra.lib"
    "${TERRA_SAMPLE_SDK_RUNTIME_DIR}/terra.dll"
)

# 使用 IMPORTED 目标模拟独立用户工程：不链接当前构建树的 terra 目标，
# 仅链接构建目录 samples/sdk 中已经发布的 terra.lib，并包含同目录的公开头文件。
add_library(terra_sample_sdk SHARED IMPORTED GLOBAL)
set_target_properties(terra_sample_sdk PROPERTIES
    IMPORTED_IMPLIB "${TERRA_SAMPLE_SDK_LIBRARY_DIR}/terra.lib"
    IMPORTED_LOCATION "${TERRA_SAMPLE_SDK_RUNTIME_DIR}/terra.dll"
    INTERFACE_INCLUDE_DIRECTORIES "${TERRA_SAMPLE_SDK_INCLUDE_DIR}"
)

add_executable(example_single_frame_spectrometer
    single_frame/main.cpp
    single_frame/SingleFrameSpectrometerExample.cpp
    single_frame/SingleFrameSpectrometerExample.h
)

add_executable(example_serial_laser
    laser/main.cpp
)

add_executable(example_multi_frame_spectrometer
    multi_frame/main.cpp
)

# 针对单台 QCAM 的多线程采谱和参数访问测试，直接链接当前构建的 SDK。
add_executable(example_qcam_concurrency qcam_concurrency/main.cpp)
target_link_libraries(example_qcam_concurrency PRIVATE terra)
target_compile_features(example_qcam_concurrency PRIVATE cxx_std_17)
if(WIN32 AND TERRA_SHARED_LIBS)
    add_custom_command(TARGET example_qcam_concurrency POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
            "$<TARGET_FILE:terra>" "$<TARGET_FILE_DIR:example_qcam_concurrency>")
endif()

add_dependencies(example_single_frame_spectrometer package_sample_sdk)
add_dependencies(example_serial_laser package_sample_sdk)
add_dependencies(example_multi_frame_spectrometer package_sample_sdk)
target_link_libraries(example_single_frame_spectrometer PRIVATE terra_sample_sdk)
target_link_libraries(example_serial_laser PRIVATE terra_sample_sdk)
target_link_libraries(example_multi_frame_spectrometer PRIVATE terra_sample_sdk)
target_compile_features(example_single_frame_spectrometer PRIVATE cxx_std_17)
target_compile_features(example_serial_laser PRIVATE cxx_std_17)
target_compile_features(example_multi_frame_spectrometer PRIVATE cxx_std_17)
target_include_directories(example_single_frame_spectrometer PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/single_frame")

set_target_properties(example_single_frame_spectrometer PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/samples"
)
set_target_properties(example_serial_laser PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/samples"
)
set_target_properties(example_multi_frame_spectrometer PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/samples"
)

# 示例程序未重新链接时，POST_BUILD 命令不会执行。将 DLL 复制声明为独立构建产物，
# 确保 SDK 更新后示例目录始终使用构建目录 samples/sdk 中最新的发布 DLL。
set(TERRA_SAMPLE_RUNTIME_COPY "${CMAKE_BINARY_DIR}/samples/terra.dll")
add_custom_command(
    OUTPUT "${TERRA_SAMPLE_RUNTIME_COPY}"
    COMMAND ${CMAKE_COMMAND} -E make_directory "${CMAKE_BINARY_DIR}/samples"
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
        "${TERRA_SAMPLE_SDK_RUNTIME_DIR}/terra.dll"
        "${TERRA_SAMPLE_RUNTIME_COPY}"
    DEPENDS package_sample_sdk "${TERRA_SAMPLE_SDK_RUNTIME_DIR}/terra.dll"
    COMMENT "复制已发布的 Terra SDK 运行库到示例目录"
)

add_custom_target(copy_sample_sdk_runtime DEPENDS "${TERRA_SAMPLE_RUNTIME_COPY}")
add_dependencies(example_single_frame_spectrometer copy_sample_sdk_runtime)
add_dependencies(example_serial_laser copy_sample_sdk_runtime)
add_dependencies(example_multi_frame_spectrometer copy_sample_sdk_runtime)

if(MSVC)
    target_compile_options(example_single_frame_spectrometer PRIVATE /utf-8)
    target_compile_options(example_serial_laser PRIVATE /utf-8)
    target_compile_options(example_multi_frame_spectrometer PRIVATE /utf-8)
endif()
