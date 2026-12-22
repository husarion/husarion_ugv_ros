#!/usr/bin/env python3

# Copyright 2026 Husarion S.A.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Compare package.xml dependencies with what CMakeLists.txt and C++ sources use.

Reports, per package that builds C++ code:
  * find_package() / linked library with no matching package.xml entry,
  * `#include <pkg/...>` of a declared package that CMake never find_package()s,
  * <depend>/<build_depend> on a ROS package that nothing in the build uses
    (it belongs in <exec_depend> or should be removed).
"""

import argparse
import os
import re
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

# CMake package or library name -> rosdep keys / ROS packages that provide it.
SYSTEM_NAMES: dict[str, set[str]] = {
    "Boost": {"libboost-dev"},
    "GeographicLib": {"geographiclib"},
    "OpenSSL": {"openssl", "libssl-dev"},
    "OpenSSL::SSL": {"openssl", "libssl-dev"},
    "OpenSSL::Crypto": {"openssl", "libssl-dev"},
    "PkgConfig": {"pkg-config"},
    "png": {"libpng-dev"},
    "yaml-cpp": {"yaml-cpp", "yaml_cpp_vendor"},
}
# Provided by CMake itself or by the toolchain.
BUILTIN_NAMES = {"Threads", "Threads::Threads", "pthread", "dl", "m", "stdc++fs"}
# ament_cmake re-exports these, so <buildtool_depend>ament_cmake</buildtool_depend> covers them.
AMENT_CMAKE_EXPORTS_RE = re.compile(
    r"ament_cmake_(core|python|test|libraries|target_dependencies|version|gen_version_h|export_\w+)"
)
BUILD_TAGS = ("depend", "build_depend", "buildtool_depend", "build_export_depend")
ALL_TAGS = BUILD_TAGS + ("test_depend", "exec_depend")
CPP_SUFFIXES = {".c", ".cc", ".cpp", ".cxx", ".h", ".hh", ".hpp", ".hxx"}
TARGET_DEF_COMMANDS = {
    "add_library",
    "add_executable",
    "ament_add_gtest",
    "ament_add_gmock",
    "ament_add_ros_isolated_gtest",
    "ament_add_ros_isolated_gmock",
    "generate_parameter_library",
}
LINK_KEYWORDS = {"PUBLIC", "PRIVATE", "INTERFACE", "debug", "optimized", "general"}

COMMAND_RE = re.compile(r"^\s*([A-Za-z_][A-Za-z0-9_]*)\s*\(", re.MULTILINE)
INCLUDE_RE = re.compile(r'^\s*#\s*include\s*[<"]([A-Za-z0-9_]+)/', re.MULTILINE)


def strip_cmake_comments(text: str) -> str:
    return re.sub(r"#[^\n]*", "", text)


def cmake_commands(text: str) -> list[tuple[str, list[str]]]:
    """Return (command, args) for every CMake call, args split on whitespace."""
    text = strip_cmake_comments(text)
    commands = []
    for match in COMMAND_RE.finditer(text):
        start = match.end()
        depth, pos = 1, start
        while pos < len(text) and depth:
            depth += {"(": 1, ")": -1}.get(text[pos], 0)
            pos += 1
        end = pos - 1
        args = text[start:end].split()
        commands.append((match.group(1).lower(), args))
    return commands


def gz_vendor(name: str) -> str | None:
    match = re.fullmatch(r"gz-([a-z]+)(\d*)(::.*)?", name)
    return f"gz_{match.group(1)}_vendor" if match else None


def acceptable_keys(name: str) -> set[str]:
    keys = {name} | SYSTEM_NAMES.get(name, set())
    vendor = gz_vendor(name)
    if vendor:
        keys.add(vendor)
    return keys


def ros_package_names(repo_root: Path) -> set[str]:
    """Names of ROS packages visible here; anything else is taken to be a rosdep system key."""
    share_dirs = [
        Path(p) / "share" for p in os.environ.get("AMENT_PREFIX_PATH", "").split(":") if p
    ]
    share_dirs += Path("/opt/ros").glob("*/share")
    names = {p.parent.name for d in share_dirs for p in d.glob("*/package.xml")}
    names |= {p.parent.name for p in repo_root.glob("*/package.xml")}
    return names


def package_xml_deps(path: Path) -> dict[str, set[str]]:
    root = ET.parse(path).getroot()
    return {tag: {(e.text or "").strip() for e in root.findall(tag)} for tag in ALL_TAGS}


def check_package(pkg_dir: Path, ros_packages: set[str]) -> list[str]:
    cmake_file = pkg_dir / "CMakeLists.txt"
    if not cmake_file.is_file():
        return []
    name = ET.parse(pkg_dir / "package.xml").getroot().findtext("name", "").strip()
    commands = cmake_commands(cmake_file.read_text())
    variables: dict[str, list[str]] = {"PROJECT_NAME": [name]}

    def expand(token: str) -> list[str]:
        ref = re.fullmatch(r"\$\{([A-Za-z0-9_]+)\}", token)
        if ref:
            return variables.get(ref.group(1), [token])
        return [token.replace("${PROJECT_NAME}", name)]

    found: set[str] = set()
    found_in_main: set[str] = set()
    linked: set[str] = set()
    targets: set[str] = set()
    builds_cpp = False
    # One entry per open if(): whether that branch only builds when BUILD_TESTING is on.
    testing_stack = [False]
    for command, args in commands:
        if command == "if":
            testing_stack.append(testing_stack[-1] or args == ["BUILD_TESTING"])
        elif command in ("else", "elseif") and len(testing_stack) > 1:
            testing_stack[-1] = testing_stack[-2]
        elif command == "endif" and len(testing_stack) > 1:
            testing_stack.pop()
        elif command == "set" and args:
            variables[args[0]] = [v for a in args[1:] for v in expand(a)]
        elif command == "foreach" and len(args) >= 3 and args[1] == "IN" and args[2] == "ITEMS":
            variables[args[0]] = [v for a in args[3:] for v in expand(a)]
        elif command == "find_package" and args:
            found.update(expand(args[0]))
            if not testing_stack[-1]:
                found_in_main.update(expand(args[0]))
        elif command in TARGET_DEF_COMMANDS and args:
            targets.update(expand(args[0]))
            builds_cpp |= command != "generate_parameter_library"
        elif command == "target_link_libraries" and len(args) > 1:
            linked.update(v for a in args[1:] for v in expand(a))
        elif command == "ament_auto_find_build_dependencies":
            return [f"{name}: ament_cmake_auto is not supported by this check"]
    if not builds_cpp:
        return []

    deps = package_xml_deps(pkg_dir / "package.xml")
    declared = set().union(*deps.values()) - deps["exec_depend"]
    build_declared = set().union(*(deps[t] for t in BUILD_TAGS))
    errors = []

    for pkg in sorted(found - BUILTIN_NAMES):
        if "ament_cmake" in declared and AMENT_CMAKE_EXPORTS_RE.fullmatch(pkg):
            continue
        if not acceptable_keys(pkg) & declared:
            errors.append(f"{name}: find_package({pkg}) has no matching package.xml dependency")
        elif pkg in found_in_main and not acceptable_keys(pkg) & build_declared:
            errors.append(
                f"{name}: find_package({pkg}) outside BUILD_TESTING, "
                "but package.xml declares it only as <test_depend>"
            )

    for lib in sorted(linked):
        if lib in targets or lib in LINK_KEYWORDS or lib in BUILTIN_NAMES or "$" in lib:
            continue
        if "::" in lib and lib.split("::")[0] in found | {"PkgConfig"}:
            continue
        if lib.split("::")[0] in found:
            continue
        if not acceptable_keys(lib) & declared:
            errors.append(f"{name}: links '{lib}' with no matching package.xml dependency")

    included: set[str] = set()
    for source in pkg_dir.rglob("*"):
        if source.suffix in CPP_SUFFIXES and source.is_file():
            included.update(INCLUDE_RE.findall(source.read_text(errors="ignore")))
    included.discard(name)

    found_keys = {k for pkg in found for k in acceptable_keys(pkg)}
    for pkg in sorted(included & declared - found_keys):
        errors.append(f"{name}: includes <{pkg}/...> but CMake never find_package({pkg})")

    used = found_keys | {k for lib in linked for k in acceptable_keys(lib)}
    used_in_main = {k for pkg in found_in_main for k in acceptable_keys(pkg)}
    for pkg in sorted(build_declared - used_in_main):
        if pkg not in ros_packages or pkg in included - used:
            continue  # rosdep system key (autoconf, libtool, ...): invisible to CMake
        if pkg in used:
            errors.append(
                f"{name}: <depend>/<build_depend> {pkg} is only used by tests; use <test_depend>"
            )
        else:
            errors.append(
                f"{name}: <depend>/<build_depend> {pkg} is unused by the build; "
                "use <exec_depend> or drop it"
            )
    return errors


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument(
        "paths", nargs="*", type=Path, help="files that changed (default: whole repository)"
    )
    args = parser.parse_args()
    repo_root = Path(__file__).resolve().parent.parent

    packages = sorted(p.parent for p in repo_root.glob("*/package.xml"))
    if args.paths:
        changed = {
            repo_root / p.resolve().relative_to(repo_root).parts[0]
            for p in args.paths
            if p.resolve().is_relative_to(repo_root)
        }
        packages = [p for p in packages if p in changed]

    ros_packages = ros_package_names(repo_root)
    errors = [e for pkg in packages for e in check_package(pkg, ros_packages)]
    for error in errors:
        print(error, file=sys.stderr)
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
