# src/CMakeLists.txt

set(TERRA_SOURCES
        c_api/terra_c_api.cpp
        facade/SdkContext.cpp
        facade/HandleRegistry.cpp
        core/LogicalDevice.cpp
        core/DeviceModelConfigData.h
        core/ModelProfile.cpp
        services/DiscoveryService.cpp
        services/NetDiscovery.cpp
        services/DeviceDiscovery.cpp
        drivers/spectrometer/usb/UnknownSpectrometer.cpp
        drivers/spectrometer/usb/UsbMotherboardPowerInitializer.cpp
        drivers/spectrometer/usb/UsbMotherboardPowerInitializer.h
        drivers/spectrometer/network/QCAMSpectrometer11620.cpp
        drivers/spectrometer/network/QCAMSpectrometer17112.cpp
        drivers/spectrometer/network/QCAMSpectrometer1201.cpp
        drivers/spectrometer/network/QCAMSpectrometer12601.cpp
        drivers/spectrometer/network/QCATSpectrometer1402.cpp
        drivers/spectrometer/network/QCATSpectrometer7031.cpp
        drivers/spectrometer/network/QCATSpectrometer1201.cpp
        drivers/spectrometer/network/QCATSpectrometer17112.cpp
        drivers/spectrometer/network/QCATSpectrometer12601.cpp
        drivers/spectrometer/network/QCATSpectrometer13496.cpp
        drivers/spectrometer/network/QCATSpectrometer11620.cpp
        drivers/spectrometer/network/QCAMSpectrometer13496.cpp
        drivers/spectrometer/network/QCAMSpectrometer7031.cpp
        drivers/raman/B7BPRaman.cpp
        drivers/raman/B7BPRaman.h
        drivers/laser/SerialLaser.cpp
        drivers/laser/SerialLaser.h
        drivers/factory/LaserFactory.cpp
        drivers/factory/LaserFactory.h
        transports/usb/UsbTransport.cpp
        transports/serial/ISerialTransport.hpp
        transports/network/UdpTransport.cpp
        transports/network/TcpTransport.cpp
        drivers/factory/QcatSpectrometerFactory.cpp
        utils/DataConverter.cpp
        utils/AlgorithmHelper.cpp
        utils/AlgorithmHelper.h
        utils/Logger.cpp
        drivers/factory/SpectrometerFactory.cpp
        drivers/factory/SpectrometerFactory.h
        drivers/factory/NetSpectrometerFactory.cpp
        drivers/factory/NetSpectrometerFactory.h
        drivers/spectrometer/usb/RAPISpectrometer.cpp
        drivers/spectrometer/usb/RAPISpectrometer.h
        drivers/spectrometer/usb/QMHSSpectrometer.cpp
        drivers/spectrometer/usb/QMHSSpectrometer.h
        drivers/spectrometer/usb/TRESSpectrometer.cpp
        drivers/spectrometer/usb/TRESSpectrometer.h
        drivers/spectrometer/usb/GODPSpectrometer.cpp
        drivers/spectrometer/usb/GODPSpectrometer.h
        drivers/spectrometer/usb/TREHSpectrometer.cpp
        drivers/spectrometer/usb/TREHSpectrometer.h
        utils/utils.cpp
        utils/utils.h
        drivers/spectrometer/usb/GODZSpectrometer.cpp
        drivers/spectrometer/usb/GODZSpectrometer.h
)

# NetSpectrometerFactory 直接创建 QCAM 具体类型，对象大小依赖两个驱动头文件；显式声明依赖避免增删成员后复用旧工厂对象文件。
set(qcam_factory_header_dependencies
        "${CMAKE_CURRENT_SOURCE_DIR}/drivers/spectrometer/network/QCATSpectrometer1402.h"
        "${CMAKE_CURRENT_SOURCE_DIR}/drivers/spectrometer/network/QCAMSpectrometer11620.h"
        "${CMAKE_CURRENT_SOURCE_DIR}/drivers/spectrometer/network/QCAMSpectrometer17112.h"
        "${CMAKE_CURRENT_SOURCE_DIR}/drivers/spectrometer/network/QCAMSpectrometer1201.h"
        "${CMAKE_CURRENT_SOURCE_DIR}/drivers/spectrometer/network/QCAMSpectrometer12601.h"
        "${CMAKE_CURRENT_SOURCE_DIR}/drivers/spectrometer/network/QCAMSpectrometer13496.h"
        "${CMAKE_CURRENT_SOURCE_DIR}/drivers/spectrometer/network/QCAMSpectrometer7031.h"
)

set_source_files_properties(
        drivers/factory/NetSpectrometerFactory.cpp
        PROPERTIES
        OBJECT_DEPENDS
        "${qcam_factory_header_dependencies}"
)

# SpectrometerFactory 直接创建 USB 光谱仪具体类型，对象大小依赖各驱动头文件；显式声明依赖避免增删成员后复用旧工厂对象文件。
set(usb_factory_header_dependencies
        "${CMAKE_CURRENT_SOURCE_DIR}/drivers/spectrometer/usb/GODPSpectrometer.h"
        "${CMAKE_CURRENT_SOURCE_DIR}/drivers/spectrometer/usb/QMHSSpectrometer.h"
        "${CMAKE_CURRENT_SOURCE_DIR}/drivers/spectrometer/usb/TREHSpectrometer.h"
)

set_source_files_properties(
        drivers/factory/SpectrometerFactory.cpp
        PROPERTIES
        OBJECT_DEPENDS
        "${usb_factory_header_dependencies}"
)

if(WIN32)
    list(APPEND TERRA_SOURCES
            transports/serial/SerialTransportWin32.cpp
            transports/serial/SerialTransportWin32.h)
    set(LIBUSB_INCLUDE "${CMAKE_CURRENT_SOURCE_DIR}/../libs/include")
    set(LIBUSB_LIB "${CMAKE_CURRENT_SOURCE_DIR}/../libs/libusb-1.0.lib")
else()
    list(APPEND TERRA_SOURCES
            transports/serial/SerialTransportPosix.cpp
            transports/serial/SerialTransportPosix.h)
    find_package(PkgConfig REQUIRED)
    pkg_check_modules(LIBUSB REQUIRED IMPORTED_TARGET libusb-1.0)
    find_package(Threads REQUIRED)
endif()

# 为动态库和可选静态库应用完全相同的源文件、编译选项及私有依赖。
function(configure_terra_target target_name)
    target_include_directories(${target_name}
            PUBLIC
            $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/../include>
            $<INSTALL_INTERFACE:include>
            PRIVATE
            ${CMAKE_CURRENT_SOURCE_DIR}
    )

    if(WIN32)
        target_include_directories(${target_name} PRIVATE ${LIBUSB_INCLUDE})
        target_link_libraries(${target_name} PRIVATE ${LIBUSB_LIB} ws2_32 iphlpapi)
        target_compile_definitions(${target_name} PRIVATE _CRT_SECURE_NO_WARNINGS)
    else()
        target_link_libraries(${target_name} PRIVATE PkgConfig::LIBUSB Threads::Threads)
    endif()

    # 使用静态链接的 spdlog，避免动态库使用者额外部署日志 DLL。
    target_link_libraries(${target_name} PRIVATE spdlog::spdlog)

    if(MSVC)
        target_compile_options(${target_name} PRIVATE /W4 /std:c++17)
        target_compile_definitions(${target_name} PRIVATE _SCL_SECURE_NO_WARNINGS)
    else()
        target_compile_options(${target_name} PRIVATE -Wall -Wextra -Wpedantic)
    endif()
endfunction()

if(TERRA_SHARED_LIBS)
    add_library(terra SHARED ${TERRA_SOURCES})
else()
    add_library(terra STATIC ${TERRA_SOURCES})
    target_compile_definitions(terra PUBLIC TERRA_STATIC_DEFINE)
endif()
configure_terra_target(terra)

# 发布包同时提供动态库和静态库；常规开发构建默认不重复编译静态库。
if(TERRA_BUILD_STATIC_LIBRARY)
    add_library(terra_static STATIC ${TERRA_SOURCES})
    target_compile_definitions(terra_static PUBLIC TERRA_STATIC_DEFINE)
    configure_terra_target(terra_static)
endif()

# =========================
# ✅ 关键修复点：SHARED 时定义 terra_EXPORTS
# 让 terra_export.h 里的 #ifdef terra_EXPORTS 走 dllexport 分支
# =========================
if(TERRA_SHARED_LIBS AND WIN32)
    target_compile_definitions(terra PRIVATE terra_EXPORTS)
    # 为了保险（如果头文件大小写不一致），也可以同时加上：
    target_compile_definitions(terra PRIVATE TERRA_EXPORTS)
endif()

# =========================
# 导出宏头文件：
# 不要把生成的头文件“覆盖拷贝到源码 include/”，而是放到 build 目录，
# 让 target 的 PUBLIC include 目录把它带给测试目标。
# =========================
include(GenerateExportHeader)
generate_export_header(terra
        BASE_NAME TERRA
        EXPORT_MACRO_NAME TERRA_API
        NO_EXPORT_MACRO_NAME TERRA_NO_EXPORT
        EXPORT_FILE_NAME ${CMAKE_CURRENT_BINARY_DIR}/terra_export.h
)

# 让当前构建中的调用方（例如 terra_tests）能找到生成的 terra_export.h；
# 安装包使用 include/terra 中的公开头文件，不能导出 build 绝对路径。
target_include_directories(terra PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_BINARY_DIR}>)

message(STATUS "Terra library configured successfully")
