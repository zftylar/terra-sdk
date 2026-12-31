# tests/CMakeLists.txt
if(WIN32)
    # 实机广播发现测试，不加入自动CTest，避免依赖网卡和设备。
    add_executable(test_qcat_udp_discovery QCAT/test_qcat_udp_discovery.cpp)
    target_compile_features(test_qcat_udp_discovery PRIVATE cxx_std_11)
    target_link_libraries(test_qcat_udp_discovery PRIVATE ws2_32)
endif()

# QCAT实机帧率测试，需指定设备；不加入自动CTest。
add_executable(test_qcat_detect_rate QCAT/test_qcat_detect_rate.cpp)
add_executable(test_qcat_spectrometer_interfaces QCAT/test_qcat_spectrometer_interfaces.cpp)
target_include_directories(test_qcat_spectrometer_interfaces PRIVATE ${CMAKE_SOURCE_DIR}/include ${CMAKE_SOURCE_DIR}/src)
target_link_libraries(test_qcat_spectrometer_interfaces PRIVATE terra)
if(MSVC)
    target_compile_options(test_qcat_spectrometer_interfaces PRIVATE /utf-8)
endif()
target_include_directories(test_qcat_detect_rate PRIVATE ${CMAKE_SOURCE_DIR}/include)
target_link_libraries(test_qcat_detect_rate PRIVATE terra)
if(WIN32)
    # DLL更新不一定触发测试程序重新链接，因此每次构建目标都同步运行目录DLL。
    add_custom_target(copy_terra_for_qcat_detect_rate
        COMMAND ${CMAKE_COMMAND} -E copy_if_different $<TARGET_FILE:terra> "${CMAKE_CURRENT_BINARY_DIR}"
        DEPENDS terra)
    add_dependencies(test_qcat_detect_rate copy_terra_for_qcat_detect_rate)
    add_dependencies(test_qcat_spectrometer_interfaces copy_terra_for_qcat_detect_rate)
endif()

add_executable(test_qcat_driver test_qcat_driver.cpp
    ${CMAKE_SOURCE_DIR}/src/drivers/spectrometer/network/QCATSpectrometer1402.cpp
    ${CMAKE_SOURCE_DIR}/src/drivers/spectrometer/network/QCATSpectrometer7031.cpp
    ${CMAKE_SOURCE_DIR}/src/drivers/spectrometer/network/QCATSpectrometer1201.cpp
    ${CMAKE_SOURCE_DIR}/src/drivers/spectrometer/network/QCATSpectrometer17112.cpp
    ${CMAKE_SOURCE_DIR}/src/drivers/spectrometer/network/QCATSpectrometer12601.cpp
    ${CMAKE_SOURCE_DIR}/src/drivers/spectrometer/network/QCATSpectrometer13496.cpp
    ${CMAKE_SOURCE_DIR}/src/drivers/spectrometer/network/QCATSpectrometer11620.cpp
    ${CMAKE_SOURCE_DIR}/src/core/ModelProfile.cpp
    ${CMAKE_SOURCE_DIR}/src/utils/AlgorithmHelper.cpp
    ${CMAKE_SOURCE_DIR}/src/utils/DataConverter.cpp
    ${CMAKE_SOURCE_DIR}/src/utils/utils.cpp
    ${CMAKE_SOURCE_DIR}/src/utils/Logger.cpp)
target_link_libraries(test_qcat_driver PRIVATE spdlog::spdlog)
add_test(NAME qcat_driver COMMAND test_qcat_driver)
set_tests_properties(qcat_driver PROPERTIES TIMEOUT 20)

add_executable(test_qcat_factory test_qcat_factory.cpp
    ${CMAKE_SOURCE_DIR}/src/drivers/factory/QcatSpectrometerFactory.cpp
    ${CMAKE_SOURCE_DIR}/src/transports/network/TcpTransport.cpp
    ${CMAKE_SOURCE_DIR}/src/core/ModelProfile.cpp
    ${CMAKE_SOURCE_DIR}/src/utils/Logger.cpp)
target_link_libraries(test_qcat_factory PRIVATE spdlog::spdlog)
if(WIN32)
    target_link_libraries(test_qcat_factory PRIVATE ws2_32)
endif()
add_test(NAME qcat_factory COMMAND test_qcat_factory)

add_executable(test_tcp_transport test_tcp_transport.cpp ${CMAKE_SOURCE_DIR}/src/transports/network/TcpTransport.cpp)
target_compile_features(test_tcp_transport PRIVATE cxx_std_11)
if(WIN32)
    target_link_libraries(test_tcp_transport PRIVATE ws2_32)
else()
    find_package(Threads REQUIRED)
    target_link_libraries(test_tcp_transport PRIVATE Threads::Threads)
endif()
add_test(NAME tcp_transport COMMAND test_tcp_transport)
set_tests_properties(tcp_transport PROPERTIES TIMEOUT 15)

cmake_minimum_required(VERSION 3.16)

# GoogleTest 由工程根目录统一配置，测试目标直接复用已创建的依赖。

add_compile_options(
        "$<$<C_COMPILER_ID:MSVC>:/utf-8>"
        "$<$<CXX_COMPILER_ID:MSVC>:/utf-8>"
)

# ══════════════════════════════════════════════════════════════════
#  ✅ 只编译 test_scan_devices.cpp，其余暂时禁用
# ══════════════════════════════════════════════════════════════════
set(TEST_SOURCES
    test_scan_devices.cpp
    # test_transport.cpp           # 暂时禁用
    # test_spectrometer_driver.cpp # 暂时禁用
    # test_c_api.cpp               # 暂时禁用
)

add_executable(terra_tests ${TEST_SOURCES})

# 不依赖硬件，验证设备命令队列并发关闭与待执行任务取消。
add_executable(test_device_command_executor_concurrency test_device_command_executor_concurrency.cpp)
target_include_directories(test_device_command_executor_concurrency PRIVATE ${CMAKE_SOURCE_DIR}/src)
target_link_libraries(test_device_command_executor_concurrency PRIVATE terra)
add_test(NAME device_command_executor_concurrency COMMAND test_device_command_executor_concurrency)

# 模拟USB设备验证多缓存型号的队列饱和和关闭。
add_executable(test_buffered_usb_concurrency test_buffered_usb_concurrency.cpp
    ${CMAKE_SOURCE_DIR}/src/core/ModelProfile.cpp
    ${CMAKE_SOURCE_DIR}/src/drivers/spectrometer/usb/UsbMotherboardPowerInitializer.cpp
    ${CMAKE_SOURCE_DIR}/src/drivers/spectrometer/usb/UnknownSpectrometer.cpp
    ${CMAKE_SOURCE_DIR}/src/utils/AlgorithmHelper.cpp
    ${CMAKE_SOURCE_DIR}/src/utils/DataConverter.cpp
    ${CMAKE_SOURCE_DIR}/src/utils/utils.cpp
    ${CMAKE_SOURCE_DIR}/src/utils/Logger.cpp)
target_link_libraries(test_buffered_usb_concurrency PRIVATE spdlog::spdlog)
target_include_directories(test_buffered_usb_concurrency PRIVATE ${CMAKE_SOURCE_DIR}/src)
target_link_libraries(test_buffered_usb_concurrency PRIVATE terra)
add_test(NAME buffered_usb_concurrency COMMAND test_buffered_usb_concurrency)
set_tests_properties(buffered_usb_concurrency PROPERTIES TIMEOUT 30)

# 模拟串口验证激光器关闭时的命令取消和关闭顺序。
add_executable(test_serial_laser_concurrency test_serial_laser_concurrency.cpp)
target_include_directories(test_serial_laser_concurrency PRIVATE ${CMAKE_SOURCE_DIR}/src)
target_link_libraries(test_serial_laser_concurrency PRIVATE terra)
add_test(NAME serial_laser_concurrency COMMAND test_serial_laser_concurrency)
set_tests_properties(serial_laser_concurrency PROPERTIES TIMEOUT 30)

# 使用可控UDP传输验证QCAM-17112的帧队列、饱和关闭及故障边界。
add_executable(test_qcam_17112_simulated
    QCAM/test_qcam_17112_simulated.cpp
    ${CMAKE_SOURCE_DIR}/src/drivers/spectrometer/network/QCAMSpectrometer17112.cpp
    ${CMAKE_SOURCE_DIR}/src/utils/AlgorithmHelper.cpp
    ${CMAKE_SOURCE_DIR}/src/utils/DataConverter.cpp
    ${CMAKE_SOURCE_DIR}/src/utils/utils.cpp
    ${CMAKE_SOURCE_DIR}/src/utils/Logger.cpp)
target_include_directories(test_qcam_17112_simulated PRIVATE ${CMAKE_SOURCE_DIR}/src ${CMAKE_SOURCE_DIR}/include)
target_link_libraries(test_qcam_17112_simulated PRIVATE spdlog::spdlog)
add_test(NAME qcam_17112_simulated COMMAND test_qcam_17112_simulated)
set_tests_properties(qcam_17112_simulated PROPERTIES TIMEOUT 30)

# 使用相同受控UDP场景验证其他QCAM型号的队列和连续采集行为。
foreach(qcam_model 11620 1201 12601 13496 7031)
    add_executable(test_qcam_${qcam_model}_simulated
        QCAM/test_qcam_17112_simulated.cpp
        ${CMAKE_SOURCE_DIR}/src/drivers/spectrometer/network/QCAMSpectrometer${qcam_model}.cpp
        ${CMAKE_SOURCE_DIR}/src/utils/AlgorithmHelper.cpp
        ${CMAKE_SOURCE_DIR}/src/utils/DataConverter.cpp
        ${CMAKE_SOURCE_DIR}/src/utils/utils.cpp
        ${CMAKE_SOURCE_DIR}/src/utils/Logger.cpp)
    target_compile_definitions(test_qcam_${qcam_model}_simulated PRIVATE QCAM_TEST_${qcam_model})
    target_include_directories(test_qcam_${qcam_model}_simulated PRIVATE ${CMAKE_SOURCE_DIR}/src ${CMAKE_SOURCE_DIR}/include)
    target_link_libraries(test_qcam_${qcam_model}_simulated PRIVATE spdlog::spdlog)
    add_test(NAME qcam_${qcam_model}_simulated COMMAND test_qcam_${qcam_model}_simulated)
    set_tests_properties(qcam_${qcam_model}_simulated PROPERTIES TIMEOUT 30)
endforeach()

# RAPI光谱仪硬件帧率测试，使用单帧getSpectrum采集。
add_executable(test_rapi_detect_rate RAPI/test_rapi_detect_rate.cpp)

# RAPI 多线程读写和连续采集硬件测试。
add_executable(test_rapi_concurrency RAPI/test_rapi_concurrency.cpp)
target_link_libraries(test_rapi_concurrency PRIVATE terra)

# GODZ光谱仪硬件帧率测试，使用单帧getSpectrum采集。
add_executable(test_godz_detect_rate GODZ/test_godz_detect_rate.cpp)

# TRES光谱仪硬件帧率测试，使用单帧getSpectrum采集。
add_executable(test_tres_detect_rate TRES/test_tres_detect_rate.cpp)

# GODP有缓存光谱仪硬件帧率测试，按设备返回的缓存光谱数量统计帧数。
add_executable(test_godp_detect_rate GODP/test_godp_detect_rate.cpp)

# GODP 多线程帧缓存采集和参数读写硬件测试。
add_executable(test_godp_concurrency GODP/test_godp_concurrency.cpp)
target_link_libraries(test_godp_concurrency PRIVATE terra)

# GODP有缓存光谱仪接口硬件测试，覆盖ISpectrometer与IBufferedSpectrometer。
add_executable(test_godp_spectrometer_interfaces GODP/test_godp_spectrometer_interfaces.cpp)

# RAPI光谱仪接口硬件测试，覆盖ISpectrometer。
add_executable(test_rapi_spectrometer_interfaces RAPI/test_rapi_spectrometer_interfaces.cpp)

# RAPI单缓存光谱仪连续采集测试，覆盖采集参数排队和积分时间缓存读取。
add_executable(test_rapi_spectrum_streaming RAPI/test_rapi_spectrum_streaming.cpp)

# B7BP拉曼一体机硬件测试；光谱采集与RAPI一致，并覆盖集成激光器和拉曼专属接口。
add_executable(test_b7bp_detect_rate B7BP/test_b7bp_detect_rate.cpp)
add_executable(test_b7bp_concurrency B7BP/test_b7bp_concurrency.cpp)
target_link_libraries(test_b7bp_concurrency PRIVATE terra)
add_executable(test_b7bp_raman_interfaces B7BP/test_b7bp_raman_interfaces.cpp)
# B7BP单次拉曼采集测试，会以400mW开启激光，需确认现场激光安全后手动运行。
add_executable(test_b7bp_raman_acquisition B7BP/test_b7bp_raman_acquisition.cpp)

# 串口激光器安全接口测试，只读取状态和校正参数，不开启发射或电源。
add_executable(test_serial_laser_interfaces Laser/test_serial_laser_interfaces.cpp)

# 串口激光器只读并发与关闭硬件测试。
add_executable(test_serial_laser_concurrency_hardware Laser/test_serial_laser_concurrency_hardware.cpp)
target_link_libraries(test_serial_laser_concurrency_hardware PRIVATE terra)

# TRES光谱仪接口硬件测试，覆盖ISpectrometer。
add_executable(test_tres_spectrometer_interfaces TRES/test_tres_spectrometer_interfaces.cpp)

# GODP连续采集实机测试，覆盖单帧采集、参数原子更新、TEC读取和停止采集。
add_executable(test_godp_spectrum_streaming GODP/test_godp_spectrum_streaming.cpp)

# QCAM网口连续采集实机测试，覆盖单帧采集、动态参数更新、TEC读取和停止采集。
add_executable(test_qcam_spectrum_streaming QCAM/test_qcam_spectrum_streaming.cpp)

# QCAM网口光谱仪接口硬件测试，覆盖ISpectrometer与IBufferedSpectrometer。
add_executable(test_qcam_spectrometer_interfaces QCAM/test_qcam_spectrometer_interfaces.cpp)

# GODZ光谱仪接口硬件测试，覆盖ISpectrometer。
add_executable(test_godz_spectrometer_interfaces GODZ/test_godz_spectrometer_interfaces.cpp)

# GODZ单缓存光谱仪连续采集测试，覆盖同设备FIFO命令串行。
add_executable(test_godz_spectrum_streaming GODZ/test_godz_spectrum_streaming.cpp)

# QCAM网口光谱仪硬件帧率测试，按设备端缓存实际返回的帧数统计帧率。
add_executable(test_qcam_detect_rate QCAM/test_qcam_detect_rate.cpp)

# QMHS有缓存光谱仪硬件帧率测试，由驱动内部自动等待帧缓存就绪。
add_executable(test_qmhs_detect_rate QMHS/test_qmhs_detect_rate.cpp)

# QMHS 多线程帧缓存采集和参数读写硬件测试。
add_executable(test_qmhs_concurrency QMHS/test_qmhs_concurrency.cpp)
target_link_libraries(test_qmhs_concurrency PRIVATE terra)

# 网口QCAM光谱仪硬件帧率测试，初始化使用terra_connect_net_device。
add_executable(test_detect_rate_net QCAM/test_detect_rate_net.cpp)

# Compile-only validation for the header-only public C++ wrapper.
add_library(terra_cpp_header_check OBJECT test_cpp_api_compile.cpp)
target_include_directories(terra_cpp_header_check PRIVATE ${CMAKE_SOURCE_DIR}/include)
target_compile_features(terra_cpp_header_check PRIVATE cxx_std_17)
target_link_libraries(test_rapi_detect_rate PRIVATE terra)
target_link_libraries(test_godz_detect_rate PRIVATE terra)
target_link_libraries(test_tres_detect_rate PRIVATE terra)
target_link_libraries(test_godp_detect_rate PRIVATE terra)
target_link_libraries(test_godp_spectrometer_interfaces PRIVATE terra)
target_link_libraries(test_rapi_spectrometer_interfaces PRIVATE terra)
target_link_libraries(test_rapi_spectrum_streaming PRIVATE terra)
target_link_libraries(test_godz_spectrometer_interfaces PRIVATE terra)
target_link_libraries(test_godz_spectrum_streaming PRIVATE terra)
target_link_libraries(test_b7bp_detect_rate PRIVATE terra)
target_link_libraries(test_b7bp_raman_interfaces PRIVATE terra)
target_link_libraries(test_b7bp_raman_acquisition PRIVATE terra)
target_link_libraries(test_serial_laser_interfaces PRIVATE terra)
target_link_libraries(test_tres_spectrometer_interfaces PRIVATE terra)
target_link_libraries(test_godp_spectrum_streaming PRIVATE terra)
target_link_libraries(test_qcam_spectrum_streaming PRIVATE terra)
target_link_libraries(test_qcam_spectrometer_interfaces PRIVATE terra)
target_link_libraries(test_qcam_detect_rate PRIVATE terra)
target_link_libraries(test_qmhs_detect_rate PRIVATE terra)
target_link_libraries(test_detect_rate_net PRIVATE terra)
target_include_directories(test_rapi_detect_rate PRIVATE
        ${CMAKE_SOURCE_DIR}/include
        ${CMAKE_SOURCE_DIR}/src
)
target_include_directories(test_tres_detect_rate PRIVATE
        ${CMAKE_SOURCE_DIR}/include
        ${CMAKE_SOURCE_DIR}/src
)
target_include_directories(test_godz_detect_rate PRIVATE
        ${CMAKE_SOURCE_DIR}/include
        ${CMAKE_SOURCE_DIR}/src
)
target_include_directories(test_godp_detect_rate PRIVATE
        ${CMAKE_SOURCE_DIR}/include
        ${CMAKE_SOURCE_DIR}/src
)
target_include_directories(test_godp_spectrometer_interfaces PRIVATE
        ${CMAKE_SOURCE_DIR}/include
        ${CMAKE_SOURCE_DIR}/src
)
target_include_directories(test_rapi_spectrometer_interfaces PRIVATE
        ${CMAKE_SOURCE_DIR}/include
        ${CMAKE_SOURCE_DIR}/src
)
target_include_directories(test_rapi_spectrum_streaming PRIVATE
        ${CMAKE_SOURCE_DIR}/include
        ${CMAKE_SOURCE_DIR}/src
)
target_include_directories(test_godz_spectrometer_interfaces PRIVATE
        ${CMAKE_SOURCE_DIR}/include
        ${CMAKE_SOURCE_DIR}/src
)
target_include_directories(test_godz_spectrum_streaming PRIVATE
        ${CMAKE_SOURCE_DIR}/include
        ${CMAKE_SOURCE_DIR}/src
)
target_include_directories(test_b7bp_detect_rate PRIVATE
        ${CMAKE_SOURCE_DIR}/include
        ${CMAKE_SOURCE_DIR}/src
)
target_include_directories(test_b7bp_raman_interfaces PRIVATE
        ${CMAKE_SOURCE_DIR}/include
        ${CMAKE_SOURCE_DIR}/src
)
target_include_directories(test_b7bp_raman_acquisition PRIVATE
        ${CMAKE_SOURCE_DIR}/include
        ${CMAKE_SOURCE_DIR}/src
)
target_include_directories(test_serial_laser_interfaces PRIVATE
        ${CMAKE_SOURCE_DIR}/include
        ${CMAKE_SOURCE_DIR}/src
)
target_include_directories(test_tres_spectrometer_interfaces PRIVATE
        ${CMAKE_SOURCE_DIR}/include
        ${CMAKE_SOURCE_DIR}/src
)
target_include_directories(test_godp_spectrum_streaming PRIVATE
        ${CMAKE_SOURCE_DIR}/include
        ${CMAKE_SOURCE_DIR}/src
)
target_include_directories(test_qcam_spectrum_streaming PRIVATE
        ${CMAKE_SOURCE_DIR}/include
        ${CMAKE_SOURCE_DIR}/src
)
target_include_directories(test_qcam_spectrometer_interfaces PRIVATE
        ${CMAKE_SOURCE_DIR}/include
        ${CMAKE_SOURCE_DIR}/src
)
target_include_directories(test_qcam_detect_rate PRIVATE
        ${CMAKE_SOURCE_DIR}/include
        ${CMAKE_SOURCE_DIR}/src
)
target_include_directories(test_qmhs_detect_rate PRIVATE
        ${CMAKE_SOURCE_DIR}/include
        ${CMAKE_SOURCE_DIR}/src
)
target_include_directories(test_detect_rate_net PRIVATE
        ${CMAKE_SOURCE_DIR}/include
        ${CMAKE_SOURCE_DIR}/src
)
set_target_properties(test_rapi_detect_rate PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/tests"
)
set_target_properties(test_tres_detect_rate PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/tests"
)
set_target_properties(test_godz_detect_rate PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/tests"
)
set_target_properties(test_godp_detect_rate PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/tests"
)
set_target_properties(test_godp_spectrometer_interfaces PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/tests"
)
set_target_properties(test_rapi_spectrometer_interfaces PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/tests"
)
set_target_properties(test_rapi_spectrum_streaming PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/tests"
)
set_target_properties(test_godz_spectrometer_interfaces PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/tests"
)
set_target_properties(test_godz_spectrum_streaming PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/tests"
)
set_target_properties(test_b7bp_detect_rate PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/tests"
)
set_target_properties(test_b7bp_raman_interfaces PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/tests"
)
set_target_properties(test_b7bp_raman_acquisition PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/tests"
)
set_target_properties(test_serial_laser_interfaces PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/tests"
)
set_target_properties(test_tres_spectrometer_interfaces PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/tests"
)
set_target_properties(test_godp_spectrum_streaming PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/tests"
)
set_target_properties(test_qcam_spectrum_streaming PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/tests"
)
set_target_properties(test_qcam_spectrometer_interfaces PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/tests"
)
set_target_properties(test_qcam_detect_rate PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/tests"
)
set_target_properties(test_qmhs_detect_rate PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/tests"
)
set_target_properties(test_detect_rate_net PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/tests"
)
add_custom_target(copy_terra_for_detect_rate
        COMMAND ${CMAKE_COMMAND} -E make_directory "${CMAKE_BINARY_DIR}/tests"
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
        $<TARGET_FILE:terra>
        "${CMAKE_BINARY_DIR}/tests"
        DEPENDS terra
)
add_dependencies(test_rapi_detect_rate copy_terra_for_detect_rate)
add_dependencies(test_rapi_concurrency copy_terra_for_detect_rate)
add_dependencies(test_tres_detect_rate copy_terra_for_detect_rate)
add_dependencies(test_godp_detect_rate copy_terra_for_detect_rate)
add_dependencies(test_godp_concurrency copy_terra_for_detect_rate)
add_dependencies(test_godp_spectrometer_interfaces copy_terra_for_detect_rate)
add_dependencies(test_rapi_spectrometer_interfaces copy_terra_for_detect_rate)
add_dependencies(test_rapi_spectrum_streaming copy_terra_for_detect_rate)
add_dependencies(test_godz_spectrum_streaming copy_terra_for_detect_rate)
add_dependencies(test_b7bp_detect_rate copy_terra_for_detect_rate)
add_dependencies(test_b7bp_concurrency copy_terra_for_detect_rate)
add_dependencies(test_b7bp_raman_interfaces copy_terra_for_detect_rate)
add_dependencies(test_b7bp_raman_acquisition copy_terra_for_detect_rate)
add_dependencies(test_serial_laser_interfaces copy_terra_for_detect_rate)
add_dependencies(test_serial_laser_concurrency_hardware copy_terra_for_detect_rate)
add_dependencies(test_tres_spectrometer_interfaces copy_terra_for_detect_rate)
add_dependencies(test_godp_spectrum_streaming copy_terra_for_detect_rate)
add_dependencies(test_qcam_spectrum_streaming copy_terra_for_detect_rate)
add_dependencies(test_qcam_spectrometer_interfaces copy_terra_for_detect_rate)
add_dependencies(test_qcam_detect_rate copy_terra_for_detect_rate)
add_dependencies(test_qmhs_detect_rate copy_terra_for_detect_rate)
add_dependencies(test_qmhs_concurrency copy_terra_for_detect_rate)
add_dependencies(test_detect_rate_net copy_terra_for_detect_rate)
add_dependencies(test_buffered_usb_concurrency copy_terra_for_detect_rate)
add_dependencies(test_serial_laser_concurrency copy_terra_for_detect_rate)

# 让 terra_tests 的运行时输出目录在 build/tests/
set_target_properties(terra_tests PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/tests"
)

# build 后自动把 terra.dll 拷到 build/tests/
add_custom_command(TARGET terra_tests POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
        $<TARGET_FILE:terra>
        $<TARGET_FILE_DIR:terra_tests>
)

target_link_libraries(terra_tests
    PRIVATE
        terra
        GTest::gtest
        GTest::gtest_main
)

target_include_directories(terra_tests PRIVATE
    ${CMAKE_SOURCE_DIR}/src
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/libs/include
)

if(MSVC)
    target_compile_options(terra_tests PRIVATE /utf-8)
    target_compile_options(test_rapi_detect_rate PRIVATE /utf-8)
    target_compile_options(test_tres_detect_rate PRIVATE /utf-8)
    target_compile_options(test_godp_detect_rate PRIVATE /utf-8)
    target_compile_options(test_godp_spectrometer_interfaces PRIVATE /utf-8)
    target_compile_options(test_rapi_spectrometer_interfaces PRIVATE /utf-8)
    target_compile_options(test_godz_spectrometer_interfaces PRIVATE /utf-8)
    target_compile_options(test_godz_spectrum_streaming PRIVATE /utf-8)
    target_compile_options(test_b7bp_detect_rate PRIVATE /utf-8)
    target_compile_options(test_b7bp_raman_interfaces PRIVATE /utf-8)
    target_compile_options(test_serial_laser_interfaces PRIVATE /utf-8)
    target_compile_options(test_tres_spectrometer_interfaces PRIVATE /utf-8)
    target_compile_options(test_godp_spectrum_streaming PRIVATE /utf-8)
    target_compile_options(test_qcam_spectrum_streaming PRIVATE /utf-8)
    target_compile_options(test_qcam_spectrometer_interfaces PRIVATE /utf-8)
    target_compile_options(test_qcam_detect_rate PRIVATE /utf-8)
    target_compile_options(test_qmhs_detect_rate PRIVATE /utf-8)
    target_compile_options(test_detect_rate_net PRIVATE /utf-8)
    target_compile_options(terra_cpp_header_check PRIVATE /utf-8)
endif()

include(GoogleTest)
gtest_discover_tests(terra_tests)

# QCAT TCP 连续采集实机验证，需要连接设备，不加入自动 CTest。
add_executable(test_qcat_spectrum_streaming QCAT/test_qcat_spectrum_streaming.cpp)
target_include_directories(test_qcat_spectrum_streaming PRIVATE ${CMAKE_SOURCE_DIR}/include ${CMAKE_SOURCE_DIR}/src)
target_link_libraries(test_qcat_spectrum_streaming PRIVATE terra)
if(WIN32)
    add_dependencies(test_qcat_spectrum_streaming copy_terra_for_qcat_detect_rate)
endif()
if(MSVC)
    target_compile_options(test_qcat_spectrum_streaming PRIVATE /utf-8)
endif()

# 软件校正纯算法与点位协议测试，无需实机。
add_executable(test_spectrum_processing test_spectrum_processing.cpp)
target_include_directories(test_spectrum_processing PRIVATE ${CMAKE_SOURCE_DIR}/src)
if(MSVC)
    target_compile_options(test_spectrum_processing PRIVATE /utf-8 /UNDEBUG)
else()
    target_compile_options(test_spectrum_processing PRIVATE -UNDEBUG)
endif()
add_test(NAME spectrum_processing COMMAND test_spectrum_processing)

# 公共采集入口端到端模拟，复用通用驱动只为提供完整接口。
add_executable(test_spectrum_processing_api test_spectrum_processing_api.cpp
    ${CMAKE_SOURCE_DIR}/src/core/LogicalDevice.cpp
    ${CMAKE_SOURCE_DIR}/src/utils/Logger.cpp)
target_include_directories(test_spectrum_processing_api PRIVATE ${CMAKE_SOURCE_DIR}/src)
target_link_libraries(test_spectrum_processing_api PRIVATE terra spdlog::spdlog)
if(MSVC)
    target_compile_options(test_spectrum_processing_api PRIVATE /utf-8 /UNDEBUG)
else()
    target_compile_options(test_spectrum_processing_api PRIVATE -UNDEBUG)
endif()
add_test(NAME spectrum_processing_api COMMAND test_spectrum_processing_api)
if(WIN32)
    add_dependencies(test_spectrum_processing_api copy_terra_for_detect_rate)
endif()
