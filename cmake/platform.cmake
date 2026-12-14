# ---- 平台宏 ----
if(WIN32)
    add_compile_definitions(TERRA_PLATFORM_WINDOWS)
    # MSVC 关闭安全函数警告
    add_compile_definitions(_CRT_SECURE_NO_WARNINGS)
elseif(ANDROID)
    add_compile_definitions(TERRA_PLATFORM_ANDROID)
elseif(UNIX)
    add_compile_definitions(TERRA_PLATFORM_LINUX)
endif()

# ---- 符号导出宏 ----
# 在 terra_export.h（由 GenerateExportHeader 生成）中自动处理
# 这里只做备用定义
if(WIN32)
    set(TERRA_API_EXPORT "__declspec(dllexport)")
    set(TERRA_API_IMPORT "__declspec(dllimport)")
else()
    set(TERRA_API_EXPORT "__attribute__((visibility(\"default\")))")
    set(TERRA_API_IMPORT "")
endif()