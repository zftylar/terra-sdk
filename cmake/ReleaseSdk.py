#!/usr/bin/env python3
"""发布 Windows SDK 并将同一发布包交付给 Flavor 和语言封装工程。"""
import argparse
import ctypes
import datetime
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile
import zipfile

ROOT = Path(__file__).resolve().parent.parent
HEADERS = ("terra.h", "terra_types.h", "terra_status.h")


def run(command, cwd=None, env=None):
    """执行命令并在失败时立即中止发布。"""
    print("执行:", subprocess.list2cmdline([str(x) for x in command]), flush=True)
    subprocess.run([str(x) for x in command], cwd=cwd, env=env, check=True)


def build_flavor(flavor, archive, env):
    """临时指定本次 SDK 发布包，构建结束或失败后恢复 Flavor 原始配置。"""
    config_path = flavor / "frontend/config/device-sdk.json"
    original = config_path.read_bytes()
    config = json.loads(original.decode("utf-8-sig"))
    config["backend"] = "terra"
    config["terraSdkZip"] = str(archive.resolve())
    try:
        config_path.write_text(json.dumps(config, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
        print("Flavor 本次 SDK:", config["terraSdkZip"], flush=True)
        run([shutil.which("npm"), "run", "pack:win"], cwd=flavor / "frontend", env=env)
    finally:
        config_path.write_bytes(original)


def signatures(text):
    """提取公开接口声明并统一空白，用于检测新增、删除和签名变化。"""
    result = {}
    for match in re.finditer(r"TERRA_API\s+([^;]+);", text, re.S):
        declaration = re.sub(r"\s+", " ", match.group(1)).strip()
        name = re.search(r"\b(terra_\w+)\s*\(", declaration)
        if name is None:
            raise ValueError("无法解析 API 声明: " + declaration)
        if name.group(1) in result:
            raise ValueError("重复 API 声明: " + name.group(1))
        result[name.group(1)] = declaration
    return result


def normalized_header(text):
    """忽略注释与空白，检测公开类型、宏及状态定义的变化。"""
    text = re.sub(r"/\*.*?\*/|//[^\n]*", "", text, flags=re.S)
    return re.sub(r"\s+", "", text)


def read_baseline(archive, version):
    """从上一版本 ZIP 读取头文件，缺失或重复时拒绝继续。"""
    root = "TerraSDK-" + version + "-win-x64/include/terra/"
    with zipfile.ZipFile(archive) as package:
        files = package.namelist()
        result = {}
        for name in HEADERS:
            entry = root + name
            if files.count(entry) != 1:
                raise ValueError("发布包缺少或重复包含 " + entry)
            result[name] = package.read(entry).decode("utf-8-sig")
        return result


def remove_version_entry(text, version, level):
    """移除待发布版本的草稿记录，保留其他历史版本；调用前须确认目标发布包不存在。"""
    heading = "#" * level
    pattern = re.compile(r"(?m)^" + heading + r"\s+" + re.escape(version) + r"(?=\s|[（(]|$)[^\n]*\n")
    matches = list(pattern.finditer(text))
    if len(matches) > 1:
        raise ValueError("版本记录重复，需人工处理: " + version)
    if not matches:
        return text
    start = matches[0].start()
    remaining = text[matches[0].end():]
    next_heading = re.search(r"(?m)^#{1," + str(level) + r"}\s+", remaining)
    end = matches[0].end() + next_heading.start() if next_heading else len(text)
    return text[:start] + text[end:]


def generate_document(header, existing, old_headers, old_version, version, date, notes):
    """根据 Doxygen 注释重建接口列表并保留历史版本记录。"""
    section = "## 接口列表"
    history = "## API 变更列表"
    if section not in existing or history not in existing:
        raise ValueError("SDK_API.md 缺少接口列表或 API 变更列表")
    intro = existing.split(section, 1)[0]
    intro = re.sub(r"^# Terra SDK .* C API 接口文档", "# Terra SDK " + version + " C API 接口文档", intro, count=1)
    old_api = signatures(old_headers["terra.h"])
    new_api = signatures(header)
    changes = []
    for name in sorted(old_api.keys() | new_api.keys()):
        if name not in old_api:
            changes.append("- 新增：`" + name + "`。")
        elif name not in new_api:
            changes.append("- 删除：`" + name + "`。")
        elif old_api[name] != new_api[name]:
            changes.append("- 签名变更：`" + name + "`。\n  - 旧：`" + old_api[name] + "`\n  - 新：`" + new_api[name] + "`")
    changed_definitions = []
    old_other = re.sub(r"TERRA_API\s+[^;]+;", "", old_headers["terra.h"], flags=re.S)
    new_other = re.sub(r"TERRA_API\s+[^;]+;", "", header, flags=re.S)
    if normalized_header(old_other) != normalized_header(new_other):
        changed_definitions.append("terra.h")
    for name in HEADERS[1:]:
        current = (ROOT / "include" / "terra" / name).read_text(encoding="utf-8-sig")
        if normalized_header(current) != normalized_header(old_headers[name]):
            changed_definitions.append(name)
    if changed_definitions:
        changes.append("- 公共类型或状态定义变更：" + "、".join("`" + x + "`" for x in changed_definitions) + "；请人工核对兼容性。")
    if not changes:
        changes.append("- 公共接口声明、类型和状态定义未检测到变化。")
    changes.append("- 版本标识：`" + old_version + "` → `" + version + "`。")
    changes.append("- 行为变化及兼容性：" + (notes.strip() if notes else "未自动判定，发布前请人工核对。"))
    pattern = re.compile(
        r"/\*\*\s*@defgroup\s+\w+\s+([^\n]+)(?:(?!\*/).)*\*/|"
        r"/\*\*((?:(?!\*/).)*)\*/\s*(TERRA_API\s+[^;]+;)", re.S)
    lines = [intro.rstrip(), "", section, ""]
    found = set()
    for match in pattern.finditer(header):
        if match.group(1):
            lines.extend(["### " + match.group(1).strip(), ""])
            continue
        comment, declaration = match.group(2), match.group(3)
        name = re.search(r"\b(terra_\w+)\s*\(", declaration)
        if not name:
            raise ValueError("无法解析文档声明")
        found.add(name.group(1))
        lines.extend(["#### `" + name.group(1) + "`", "", "```c", declaration.strip(), "```", ""])
        for raw in comment.splitlines():
            line = re.sub(r"^\s*\*\s?", "", raw).strip()
            if not line or line.startswith("@{") or line.startswith("@}"):
                continue
            line = re.sub(r"^@brief\s*", "", line)
            line = re.sub(r"^@param\s+(\w+)\s*", r"- 参数 `\1`：", line)
            line = re.sub(r"^@return\s*", "- 返回：", line)
            line = re.sub(r"^@note\s*", "- 注意：", line)
            lines.append(line)
        lines.append("")
    if found != set(new_api):
        raise ValueError("接口文档不完整: " + str(sorted(set(new_api) - found)))
    historical = existing.split(history, 1)[1].strip()
    historical = remove_version_entry(historical, version, 3).strip()
    lines.extend([history, "", "### " + version + "（" + date + "，相对 " + old_version + "）", ""])
    lines.extend(changes)
    lines.extend(["", historical, ""])
    return "\n".join(lines), bool(changed_definitions or old_api != new_api)


def sha256(data):
    """计算发布文件的 SHA-256。"""
    return hashlib.sha256(data).hexdigest()


def generate_release_notes(existing, api_document, version, date):
    """新增版本说明并保留历史记录，API 变化与接口文档保持一致。"""
    existing = remove_version_entry(existing, version, 2)
    first_version = re.search(r"(?m)^##\s+\d+\.\d+\.\d+(?=\s|[（(]|$)", existing)
    if first_version is None:
        raise ValueError("RELEASE_NOTES.md 缺少版本记录")
    if re.search(r"(?m)^##\s+" + re.escape(version) + r"(?=\s|[（(]|$)", existing):
        raise ValueError("RELEASE_NOTES.md 已有目标版本 " + version)
    version_header = re.search(r"(?m)^###\s+" + re.escape(version) + r"（[^\n]+）\s*$", api_document)
    if version_header is None:
        raise ValueError("API 文档缺少目标版本变更记录")
    remainder = api_document[version_header.end():]
    next_header = re.search(r"(?m)^###\s+\d+\.\d+\.\d+", remainder)
    api_changes = remainder[:next_header.start() if next_header else None].strip()
    if not api_changes:
        raise ValueError("API 文档目标版本变更记录为空")
    entry = (f"## {version}\n\n"
             f"- 版本：`{version}`\n"
             f"- 发布日期：{date}\n"
             f"- 发布包：`TerraSDK-{version}-win-x64.zip`。\n"
             "- 包含 Windows x64 Release 动态库、静态库、公开头文件、文档和示例。\n"
             "- API 声明与类型变化基于上一版发布包进行比较；行为和兼容性说明以人工填写为准。\n"
             "- 验证范围、设备型号及已知限制：未自动判定，发布前请人工核对。\n\n"
             "### API 及行为变化\n\n" + api_changes + "\n\n")
    return existing[:first_version.start()] + entry + existing[first_version.start():]


def select_version(current, requested=None, resume=False):
    """计算目标版本；显式版本支持同版本重发，恢复模式不能同时指定版本。"""
    if requested is not None:
        if resume:
            raise ValueError("--version 不能与 --resume-sdk 同时使用")
        if not re.fullmatch(r"(0|[1-9]\d*)\.(0|[1-9]\d*)\.(0|[1-9]\d*)", requested):
            raise ValueError("版本号必须为 major.minor.patch，例如 1.0.6")
        return requested
    major, minor, patch = map(int, current.split("."))
    return current if resume else f"{major}.{minor}.{patch + 1}"


def backup_output(path):
    """重发时将既有产物移到同目录唯一备份路径，不删除旧发布内容。"""
    if path.exists():
        suffix = datetime.datetime.now().strftime("%Y%m%d-%H%M%S-%f")
        backup = path.with_name(path.name + ".backup-" + suffix)
        path.rename(backup)
        print("已备份旧产物:", backup, flush=True)


def wrapper_command(wrapper, archive, notes, requested_version):
    """显式指定 C++ 版本时保持 C# 版本，否则递增 C# 补丁版本。"""
    return [sys.executable, wrapper / "scripts/ReleaseWrappers.py", "--sdk-archive", archive,
            "--notes-file", notes,
            "--no-auto-upgrade-version" if requested_version is not None else "--auto-upgrade-version"]


def main():
    """检查、升级、发布并同步使用同一 SDK 包的两个工程。"""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build-flavor", action="store_true", help="编译并打包 Flavor；默认跳过")
    parser.add_argument("--flavor", type=Path, default=ROOT.parent / "flavor")
    parser.add_argument("--wrapper", type=Path, default=ROOT.parent / "terra-sdk-wrapper")
    parser.add_argument("--build", type=Path, default=ROOT / "build", help="独立发布临时构建目录的父目录")
    parser.add_argument("--version", help="指定 SDK 版本（如 1.0.6），允许同版本重发并备份旧产物")
    parser.add_argument("--notes", default="", help="本版本行为变化及兼容性说明")
    parser.add_argument("--allow-api-changes", action="store_true", help="确认应用绑定已适配 API 变更后继续")
    parser.add_argument("--check", action="store_true", help="只检查和预览，不修改任何文件")
    parser.add_argument("--resume-sdk", action="store_true", help="恢复当前版本尚未生成 ZIP 的 SDK 发布，不再递增版本")
    args = parser.parse_args()
    cmake_file = ROOT / "CMakeLists.txt"
    version_file = ROOT / "include/terra/terra_version.h"
    doc_file = ROOT / "doc/SDK_API.md"
    release_notes_file = ROOT / "RELEASE_NOTES.md"
    original = {path: path.read_bytes() for path in (cmake_file, version_file, doc_file, release_notes_file)}
    cmake_text = original[cmake_file].decode("utf-8-sig")
    version_text = original[version_file].decode("utf-8-sig")
    match = re.search(r"project\(TerraSDK\s+VERSION\s+(\d+)\.(\d+)\.(\d+)", cmake_text)
    if not match:
        raise ValueError("无法读取 CMake 版本")
    major, minor, patch = map(int, match.groups())
    current = f"{major}.{minor}.{patch}"
    if args.resume_sdk and patch == 0:
        raise ValueError("当前版本没有可推断的上一个补丁版本，无法自动恢复")
    old = f"{major}.{minor}.{patch - 1}" if args.resume_sdk else current
    new = select_version(current, args.version, args.resume_sdk)
    if args.version:
        # 指定版本以低于目标版本的最近已发布 ZIP 为 API 基线，避免同版本比较漏报变更。
        candidates = []
        for archive in (ROOT / "dist").glob("TerraSDK-*-win-x64.zip"):
            found = re.fullmatch(r"TerraSDK-(\d+)\.(\d+)\.(\d+)-win-x64.zip", archive.name)
            if found:
                parts = tuple(map(int, found.groups()))
                if parts < tuple(map(int, new.split("."))):
                    candidates.append(parts)
        if not candidates:
            raise ValueError("找不到低于目标版本的 Windows SDK 基线 ZIP")
        old = ".".join(map(str, max(candidates)))
    for key, value in (("MAJOR", major), ("MINOR", minor), ("PATCH", patch), ("STR", '"' + current + '"')):
        if not re.search(r"^#define\s+TERRA_VERSION_" + key + r"\s+" + re.escape(str(value)) + r"\s*$", version_text, re.M):
            raise ValueError("版本文件与 CMake 版本不一致: " + key)
    baseline = ROOT / "dist" / f"TerraSDK-{old}-win-x64.zip"
    target = ROOT / "dist" / f"TerraSDK-{new}-win-x64.zip"
    source_target = ROOT / "dist" / f"TerraSDK-{new}-linux-source.zip"
    if not baseline.is_file():
        raise ValueError("缺少上一版本基线: " + str(baseline))
    if source_target.exists() and not args.version:
        raise ValueError("源码包目标版本已经存在，拒绝覆盖: " + str(source_target))
    if target.exists() and not args.version:
        raise ValueError("目标版本已经存在，拒绝覆盖: " + str(target))
    required_paths = [args.wrapper / "scripts/ReleaseWrappers.py", args.wrapper / "c_sharp/c_sharp.csproj",
                      args.wrapper / "python/build_windows.py"]
    if args.build_flavor:
        required_paths.extend([args.flavor / "frontend/config/device-sdk.json", args.flavor / "frontend/package.json"])
    for path in required_paths:
        if not path.is_file():
            raise ValueError("未找到应用工程文件: " + str(path))
    if (args.wrapper / "release/pending.json").exists():
        raise ValueError("wrapper 存在未完成发布；请先使用原 SDK ZIP 和 --resume 恢复，避免递增 C++ 版本")
    old_headers = read_baseline(baseline, old)
    header = (ROOT / "include/terra/terra.h").read_text(encoding="utf-8-sig")
    release_date = datetime.date.today().isoformat()
    if args.resume_sdk:
        doc = original[doc_file].decode("utf-8-sig")
        release_notes = original[release_notes_file].decode("utf-8-sig")
        if not re.search(r"(?m)^###\s+" + re.escape(new) + r"（", doc):
            raise ValueError("接口文档缺少当前版本记录，无法恢复发布")
        if not re.search(r"(?m)^##\s+" + re.escape(new) + r"(?=\s|[（(]|$)", release_notes):
            raise ValueError("版本说明缺少当前版本记录，无法恢复发布")
        _, changed = generate_document(header, doc, old_headers, old, new + ".preview", release_date, args.notes)
    else:
        doc, changed = generate_document(header, original[doc_file].decode("utf-8-sig"), old_headers, old, new,
                                         release_date, args.notes)
        release_notes = generate_release_notes(original[release_notes_file].decode("utf-8-sig"), doc, new, release_date)
    print(f"发布预览: {old} → {new}; API 或类型变更: {'是' if changed else '否'}", flush=True)
    print(f"Flavor: {args.flavor if args.build_flavor else '跳过'}; wrapper: {args.wrapper}; ZIP: {target}", flush=True)
    print("C# wrapper 版本: " + ("保持当前版本" if args.version else "自动递增 PATCH"), flush=True)
    print("C++ 工程源码 ZIP:", source_target, flush=True)
    if args.version:
        print("指定版本重发：既有 ZIP 和下游发布目录将改名备份，不递增 SDK 版本。", flush=True)
    if changed and not args.allow_api_changes:
        raise ValueError("检测到 API 或公开类型变更；完成两个应用的兼容性适配后使用 --allow-api-changes")
    if args.check:
        return
    if os.name != "nt":
        raise ValueError("Windows x64 发布必须在 Windows 上执行")
    for tool in ("cmake", "dotnet") + (("npm", "node") if args.build_flavor else ()):
        if shutil.which(tool) is None:
            raise ValueError("找不到工具: " + tool)
    if args.build_flavor and not (args.flavor / "frontend/node_modules").is_dir():
        raise ValueError("Flavor 缺少 frontend/node_modules")
    if shutil.which("ninja") is None:
        raise ValueError("找不到 ninja；请将 Ninja 加入 PATH 后重试")
    flavor_output = args.flavor / "exports" / ("Flavor-TerraSDK-" + new)
    wrapper_output = args.wrapper / "output/releases" / ("TerraSDK-" + new)
    downstream_outputs = [wrapper_output] + ([flavor_output] if args.build_flavor else [])
    for path in downstream_outputs:
        if path.exists() and not args.version:
            raise ValueError("目标输出目录已存在，拒绝覆盖: " + str(path))
    if args.version:
        for path in [target, source_target] + downstream_outputs:
            backup_output(path)
    patched_cmake = cmake_text[:match.start(1)] + new + cmake_text[match.end(3):]
    patched_version = version_text
    for key, value in zip(("MAJOR", "MINOR", "PATCH"), new.split(".")):
        patched_version = re.sub(r"(?m)^(#define\s+TERRA_VERSION_" + key + r"\s+)\d+",
                                 lambda m: m.group(1) + value, patched_version)
    patched_version = re.sub(r'(?m)^(#define\s+TERRA_VERSION_STR\s+)"[^\"]+"',
                             lambda m: m.group(1) + '"' + new + '"', patched_version)
    published = False
    try:
        cmake_file.write_text(patched_cmake, encoding="utf-8", newline="")
        version_file.write_text(patched_version, encoding="utf-8", newline="")
        doc_file.write_text(doc, encoding="utf-8", newline="")
        release_notes_file.write_text(release_notes, encoding="utf-8", newline="")
        # 单独运行发布脚本，避免触发 CLion 正在使用的构建目录重新生成。
        args.build.mkdir(parents=True, exist_ok=True)
        with tempfile.TemporaryDirectory(prefix="terra-package-", dir=args.build.resolve()) as temporary:
            run(["cmake", "-DSOURCE_DIR=" + str(ROOT), "-DBINARY_DIR=" + str(Path(temporary) / "release"),
                 "-DOUTPUT_DIR=" + str(ROOT / "dist"), "-DGENERATOR_NAME=Ninja", "-DPOINTER_SIZE=8",
                 "-DPROJECT_VERSION=" + new, "-P", ROOT / "cmake/PackageSdk.cmake"])
        # 同版本源码包包含完整 C++ 工程，供目标 Linux 平台自行编译。
        with tempfile.TemporaryDirectory(prefix="terra-source-", dir=args.build.resolve()) as temporary:
            run(["cmake", "-DSOURCE_DIR=" + str(ROOT), "-DBINARY_DIR=" + str(Path(temporary) / "package"),
                 "-DOUTPUT_DIR=" + str(ROOT / "dist"), "-DPROJECT_VERSION=" + new,
                 "-P", ROOT / "cmake/PackageLinuxSourceSdk.cmake"])
        with zipfile.ZipFile(source_target) as source_package:
            source_root = f"TerraSDK-{new}-linux-source/"
            required_sources = ("CMakeLists.txt", "src/CMakeLists.txt", "src/c_api/terra_c_api.cpp",
                                "src/drivers/factory/SpectrometerFactory.cpp", "include/terra/terra.h",
                                "include/terra/terra_version.h", "libs/include/libusb.h",
                                "libs/spdlog/CMakeLists.txt", "cmake/TerraSDKConfig.cmake.in",
                                "doc/SDK_API.md", "RELEASE_NOTES.md", "samples/single_frame/main.cpp")
            for name in required_sources:
                if source_package.namelist().count(source_root + name) != 1:
                    raise ValueError("源码包缺少或重复包含 " + name)
            # 校验全部源码与公开头文件，避免新型号或新接口遗漏、打入旧文件。
            for directory in ("src", "include"):
                for path in (ROOT / directory).rglob("*"):
                    if path.is_file():
                        name = source_root + path.relative_to(ROOT).as_posix()
                        if source_package.read(name) != path.read_bytes():
                            raise ValueError("源码包内容与工程不一致: " + name)
            if source_package.read(source_root + "CMakeLists.txt").decode("utf-8-sig") != patched_cmake:
                raise ValueError("源码包 CMake 版本不一致")
        with zipfile.ZipFile(target) as package:
            root = f"TerraSDK-{new}-win-x64/"
            required = ("bin/terra.dll", "lib/terra.lib", "lib/terra_static.lib", "include/terra/terra_version.h",
                        "docs/SDK_API.md", "RELEASE_NOTES.md")
            for name in required:
                if package.namelist().count(root + name) != 1:
                    raise ValueError("发布包缺少或重复包含 " + name)
            dll = package.read(root + "bin/terra.dll")
            runtime_files = {Path(name).name: package.read(name) for name in package.namelist()
                             if name.startswith(root + "bin/") and name.lower().endswith(".dll")}
            offset = int.from_bytes(dll[60:64], "little")
            if dll[:2] != b"MZ" or dll[offset:offset + 6] != b"PE\0\0\x64\x86":
                raise ValueError("发布 DLL 不是 Windows x64 PE")
            if f'"{new}"' not in package.read(root + "include/terra/terra_version.h").decode("utf-8"):
                raise ValueError("发布包版本不一致")
            if ("# Terra SDK " + new).encode("utf-8") not in package.read(root + "docs/SDK_API.md"):
                raise ValueError("发布包 API 文档版本不一致")
            if package.read(root + "RELEASE_NOTES.md").decode("utf-8-sig") != release_notes:
                raise ValueError("发布包版本说明与本次生成内容不一致")
        published = True
    finally:
        if not published:
            for path, data in original.items():
                path.write_bytes(data)
            print("发布包未通过检查，已恢复源文件；请检查构建输出。", flush=True)
    print("C++ 工程源码发布成功:", source_target, "SHA256:", sha256(source_target.read_bytes()), flush=True)
    print("SDK 发布成功:", target, "SHA256:", sha256(target.read_bytes()), flush=True)
    with tempfile.TemporaryDirectory(prefix="terra-release-") as temp:
        temp = Path(temp)
        for name, data in runtime_files.items():
            (temp / name).write_bytes(data)
        native = temp / "terra.dll"
        lib = ctypes.CDLL(str(native))
        try:
            lib.terra_version.restype = ctypes.c_char_p
            if lib.terra_version().decode("ascii") != new:
                raise ValueError("DLL terra_version 与发布版本不一致")
        finally:
            ctypes.windll.kernel32.FreeLibrary.argtypes = [ctypes.c_void_p]
            ctypes.windll.kernel32.FreeLibrary(lib._handle)
    env = os.environ.copy()
    env["FLAVOR_TERRA_SDK_ZIP"] = str(target.resolve())
    env["FLAVOR_RELEASE_DIR"] = str(flavor_output.resolve())
    errors = []
    if args.build_flavor:
        try:
            build_flavor(args.flavor, target, env)
        except (OSError, subprocess.CalledProcessError) as error:
            errors.append("Flavor: " + str(error))
    try:
        # wrapper 发布脚本先在隔离目录从本次 ZIP 更新原生 DLL，再构建和提交两个封装包。
        # MSVC 的 Platform=x64 会改变 .NET 工具输出目录，避免污染封装构建。
        wrapper_env = os.environ.copy()
        for key in list(wrapper_env):
            if key.lower() == "platform":
                del wrapper_env[key]
        run(wrapper_command(args.wrapper, target, release_notes_file, args.version), env=wrapper_env)
    except (OSError, subprocess.CalledProcessError) as error:
        errors.append("C#/Python: " + str(error))
    if errors:
        raise ValueError("C++ SDK 已发布，下游发布失败；请单独恢复失败步骤：\n" + "\n".join(errors))
    print("完成：" + ("Flavor、" if args.build_flavor else "") + "C# 和 Python 均使用 SDK", new, flush=True)
    return


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError, subprocess.CalledProcessError, zipfile.BadZipFile) as error:
        print("发布失败:", error, file=sys.stderr)
        print("如果 SDK ZIP 已生成，请保留该版本；处理失败步骤后勿重复执行版本递增。", file=sys.stderr)
        sys.exit(1)
