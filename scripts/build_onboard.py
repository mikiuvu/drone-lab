"""在 Ubuntu-22.04 WSL 中构建安装 NanoArmorVision，并测试及交叉编译 drone-onboard。"""

import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
SUBMODULE_VISION_REPO = ROOT / "third_party" / "nano-armor-vision"
SIBLING_VISION_REPO = ROOT.parent / "nano-armor-vision"
VISION_REPO = (
    SUBMODULE_VISION_REPO
    if (SUBMODULE_VISION_REPO / "CMakeLists.txt").is_file()
    else SIBLING_VISION_REPO
)
WSL = ("wsl", "-d", "Ubuntu-22.04", "--exec")


def run(*args, capture=False):
    command = [*WSL, *args]
    result = subprocess.run(command, check=True, stdout=subprocess.PIPE if capture else None)
    if capture:
        return result.stdout.decode("utf-8").strip()


def ensure_cvi_headers(vision_wsl, build_wsl):
    existing = VISION_REPO / "work" / "cvi-sdk" / "include"
    if (existing / "cviruntime.h").is_file() and (existing / "cvitpu_debug.h").is_file():
        return vision_wsl + "/work/cvi-sdk/include"
    local_out = ROOT / "build" / "cvi-sdk" / "include"
    if not ((local_out / "cviruntime.h").is_file() and (local_out / "cvitpu_debug.h").is_file()):
        subprocess.run(
            [sys.executable, str(VISION_REPO / "scripts" / "fetch_cvi_headers.py"), "--output-dir", str(local_out)],
            check=True,
        )
    return build_wsl + "/cvi-sdk/include"


def host_test(root, vision_wsl, jobs, with_vision):
    extra_args = []
    if with_vision:
        cvi_inc = ensure_cvi_headers(vision_wsl, root + "/build")
        nav_build = root + "/build/nav-host-build"
        nav_install = root + "/build/nav-host-install"
        run(
            "cmake", "-S", vision_wsl, "-B", nav_build,
            "-DCMAKE_BUILD_TYPE=Debug",
            "-DNANO_ARMOR_VISION_WITH_PNP=ON",
            "-DNANO_ARMOR_VISION_WITH_WORKER=ON",
            "-DNANO_ARMOR_VISION_WITH_JSON=ON",
            "-DNANO_ARMOR_VISION_BUILD_TESTS=ON",
            "-DNANO_ARMOR_VISION_BUILD_EXAMPLES=OFF",
            "-DNANO_ARMOR_VISION_DEFER_TEST_HOOKS=OFF",
            "-DCVI_SDK_INCLUDE_DIR=" + cvi_inc,
        )
        run("cmake", "--build", nav_build, "--parallel", jobs)
        run("cmake", "--install", nav_build, "--prefix", nav_install)
        extra_args = [
            "-DONBOARD_WITH_VISION=ON",
            "-DCMAKE_PREFIX_PATH=" + nav_install,
            "-DMOCK_CVIRUNTIME_PATH=" + nav_build + "/libmock_cviruntime.so",
        ]
    else:
        extra_args = ["-DONBOARD_WITH_VISION=OFF"]

    target = root + ("/build/onboard-host" if with_vision else "/build/onboard-host-novision")
    run(
        "cmake", "-S", root + "/onboard", "-B", target,
        "-DCMAKE_BUILD_TYPE=Debug", "-DONBOARD_BUILD_TESTS=ON",
        "-DONBOARD_STRICT=ON", "-DONBOARD_UBSAN=ON", "-DSTATIC_BUILD=OFF",
        *extra_args,
    )
    run("cmake", "--build", target, "--parallel", jobs)
    run("ctest", "--test-dir", target, "--output-on-failure")


def prepare_riscv_dep_stage(root):
    home = run("printenv", "HOME", capture=True)
    tag = hashlib.sha256(str(ROOT).encode("utf-8")).hexdigest()[:12]
    stage = f"{home}/.cache/drone-onboard-rv-{tag}"
    headers = stage + "/headers"
    cmake_root = stage + "/cmake"
    opencv_alias = stage + "/opencv"
    run("mkdir", "-p", headers, cmake_root + "/Eigen3", cmake_root + "/nlohmann_json", cmake_root + "/OpenCV")
    run("ln", "-sfn", "/usr/include/eigen3/Eigen", headers + "/Eigen")
    run("ln", "-sfn", "/usr/include/nlohmann", headers + "/nlohmann")
    run("ln", "-sfn", root + "/build/nano-opencv", opencv_alias)

    eigen_cfg = (
        'if(NOT TARGET Eigen3::Eigen)\n'
        '  add_library(Eigen3::Eigen INTERFACE IMPORTED)\n'
        f'  set_target_properties(Eigen3::Eigen PROPERTIES INTERFACE_INCLUDE_DIRECTORIES "{headers}")\n'
        'endif()\n'
        'set(Eigen3_FOUND TRUE)\n'
    )
    eigen_ver = (
        'set(PACKAGE_VERSION "3.4.0")\n'
        'set(PACKAGE_VERSION_COMPATIBLE TRUE)\n'
        'set(PACKAGE_VERSION_EXACT FALSE)\n'
    )
    json_cfg = (
        'if(NOT TARGET nlohmann_json::nlohmann_json)\n'
        '  add_library(nlohmann_json::nlohmann_json INTERFACE IMPORTED)\n'
        f'  set_target_properties(nlohmann_json::nlohmann_json PROPERTIES INTERFACE_INCLUDE_DIRECTORIES "{headers}")\n'
        'endif()\n'
        'set(nlohmann_json_FOUND TRUE)\n'
    )
    json_ver = (
        'set(PACKAGE_VERSION "3.10.5")\n'
        'set(PACKAGE_VERSION_COMPATIBLE TRUE)\n'
        'set(PACKAGE_VERSION_EXACT FALSE)\n'
    )
    libs = " ".join(f'"{opencv_alias}/lib/libopencv_{m}.so.409"' for m in ("core", "imgproc", "calib3d"))
    opencv_cfg = (
        'set(OpenCV_FOUND TRUE)\n'
        'set(OpenCV_VERSION "4.9.0")\n'
        f'set(OpenCV_INCLUDE_DIRS "{opencv_alias}/headers")\n'
        f'set(OpenCV_LIBS {libs})\n'
    )

    local_stage = ROOT / "build" / "rv-cmake-stage"
    (local_stage / "Eigen3").mkdir(parents=True, exist_ok=True)
    (local_stage / "nlohmann_json").mkdir(parents=True, exist_ok=True)
    (local_stage / "OpenCV").mkdir(parents=True, exist_ok=True)
    (local_stage / "Eigen3" / "Eigen3Config.cmake").write_text(eigen_cfg, encoding="utf-8")
    (local_stage / "Eigen3" / "Eigen3ConfigVersion.cmake").write_text(eigen_ver, encoding="utf-8")
    (local_stage / "nlohmann_json" / "nlohmann_jsonConfig.cmake").write_text(json_cfg, encoding="utf-8")
    (local_stage / "nlohmann_json" / "nlohmann_jsonConfigVersion.cmake").write_text(json_ver, encoding="utf-8")
    (local_stage / "OpenCV" / "OpenCVConfig.cmake").write_text(opencv_cfg, encoding="utf-8")
    run("cp", "-rf", root + "/build/rv-cmake-stage/.", cmake_root)
    return stage, headers, cmake_root, opencv_alias


def cross_build(root, vision_wsl, jobs, with_vision):
    toolchain = json.loads((ROOT / "config/toolchain.json").read_text(encoding="utf-8-sig"))
    c_compiler = toolchain["compiler"]
    if not c_compiler.endswith("-gcc"):
        raise ValueError("config/toolchain.json: compiler must point to *-gcc")
    cxx_compiler = toolchain.get("cxx_compiler", c_compiler.removesuffix("gcc") + "g++")

    _, headers, cmake_root, opencv_alias = prepare_riscv_dep_stage(root)

    if with_vision:
        cvi_inc = ensure_cvi_headers(vision_wsl, root + "/build")
        nav_build = root + "/build/nav-riscv64-build"
        nav_install = root + "/build/nav-riscv64-install"
        rpath_flag = f"-Wl,-rpath-link,{opencv_alias}/lib"
        run(
            "cmake", "-S", vision_wsl, "-B", nav_build,
            "-DCMAKE_SYSTEM_NAME=Linux", "-DCMAKE_SYSTEM_PROCESSOR=riscv64",
            "-DCMAKE_CXX_COMPILER=" + cxx_compiler,
            "-DCMAKE_BUILD_TYPE=Release",
            "-DNANO_ARMOR_VISION_C906_RVV07=ON",
            "-DNANO_ARMOR_VISION_WITH_PNP=ON",
            "-DNANO_ARMOR_VISION_WITH_WORKER=ON",
            "-DNANO_ARMOR_VISION_WITH_JSON=ON",
            "-DNANO_ARMOR_VISION_BUILD_TESTS=OFF",
            "-DNANO_ARMOR_VISION_BUILD_EXAMPLES=OFF",
            "-DCVI_SDK_INCLUDE_DIR=" + cvi_inc,
            "-DEigen3_DIR=" + cmake_root + "/Eigen3",
            "-Dnlohmann_json_DIR=" + cmake_root + "/nlohmann_json",
            "-DOpenCV_DIR=" + cmake_root + "/OpenCV",
            "-DCMAKE_EXE_LINKER_FLAGS=" + rpath_flag,
        )
        run("cmake", "--build", nav_build, "--parallel", jobs)
        run("cmake", "--install", nav_build, "--prefix", nav_install)

        target = root + "/build/onboard-riscv64"
        run(
            "cmake", "-S", root + "/onboard", "-B", target,
            "-DCMAKE_SYSTEM_NAME=Linux", "-DCMAKE_SYSTEM_PROCESSOR=riscv64",
            "-DCMAKE_C_COMPILER=" + c_compiler, "-DCMAKE_CXX_COMPILER=" + cxx_compiler,
            "-DCMAKE_BUILD_TYPE=Release", "-DONBOARD_BUILD_TESTS=OFF", "-DONBOARD_STRICT=ON",
            "-DONBOARD_UBSAN=OFF", "-DSTATIC_BUILD=OFF", "-DONBOARD_WITH_VISION=ON",
            "-DONBOARD_HEADER_ROOT=" + headers,
            "-DCMAKE_PREFIX_PATH=" + nav_install,
            "-DEigen3_DIR=" + cmake_root + "/Eigen3",
            "-Dnlohmann_json_DIR=" + cmake_root + "/nlohmann_json",
            "-DOpenCV_DIR=" + cmake_root + "/OpenCV",
            "-DCMAKE_EXE_LINKER_FLAGS=" + rpath_flag,
        )
        run("cmake", "--build", target, "--parallel", jobs)
        description = run("file", "-b", target + "/drone-onboard", capture=True)
        print(description, flush=True)
        if not all(token in description for token in ("ELF 64-bit", "RISC-V")):
            raise RuntimeError("drone-onboard is not a RISC-V ELF64 executable")
        mmf_sdk = ROOT / "build" / "cvi-mmf-sdk"
        if (mmf_sdk / "include" / "sample_comm.h").exists() and (mmf_sdk / "lib" / "libsample.so").exists():
            cam_out = target + "/drone-camera"
            run(
                c_compiler, "-O2", "-Wall", "-Wextra", "-std=c11",
                "-mcpu=c906fdv", "-march=rv64imafdcv0p7xthead", "-mcmodel=medany", "-mabi=lp64d",
                "-shared-libgcc",
                "-I" + root + "/build/cvi-mmf-sdk/include",
                "-I" + root + "/onboard",
                root + "/onboard/camera/cvi_camera_daemon.c",
                "-L" + root + "/build/cvi-mmf-sdk/lib",
                "-Wl,-rpath,/mnt/system/usr/lib:/mnt/system/usr/lib/3rd:/usr/lib",
                "-Wl,--no-as-needed", "-Wl,--allow-shlib-undefined",
                "-lsample", "-lsns_full", "-lisp", "-lisp_algo", "-lawb", "-lae", "-laf",
                "-lcvi_bin", "-lcvi_bin_isp", "-lcvi_ispd2", "-lvenc", "-lvdec", "-lvpu",
                "-lsys", "-lmisc", "-lini", "-latomic", "-lpthread", "-lm", "-lrt",
                "-o", cam_out,
            )
            cam_desc = run("file", "-b", cam_out, capture=True)
            print("drone-camera:", cam_desc, flush=True)
    else:
        target = root + "/build/onboard-riscv64-novision"
        run(
            "cmake", "-S", root + "/onboard", "-B", target,
            "-DCMAKE_SYSTEM_NAME=Linux", "-DCMAKE_SYSTEM_PROCESSOR=riscv64",
            "-DCMAKE_C_COMPILER=" + c_compiler, "-DCMAKE_CXX_COMPILER=" + cxx_compiler,
            "-DCMAKE_BUILD_TYPE=Release", "-DONBOARD_BUILD_TESTS=OFF", "-DONBOARD_STRICT=ON",
            "-DONBOARD_UBSAN=OFF", "-DSTATIC_BUILD=ON", "-DONBOARD_WITH_VISION=OFF",
            "-DONBOARD_HEADER_ROOT=" + headers,
        )
        run("cmake", "--build", target, "--parallel", jobs)
        description = run("file", "-b", target + "/drone-onboard", capture=True)
        print(description, flush=True)
        if not all(token in description for token in ("ELF 64-bit", "RISC-V", "statically linked")):
            raise RuntimeError("drone-onboard (no-vision) is not a statically linked RISC-V ELF64 executable")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", nargs="?", choices=("all", "test", "cross"), default="all")
    parser.add_argument("--jobs", type=int, default=4, help="并行编译数")
    parser.add_argument("--no-vision", action="store_true", help="关闭 NanoArmorVision 构建纯定位静态版")
    args = parser.parse_args()
    if args.jobs < 1:
        parser.error("--jobs 必须为正整数")
    if not args.no_vision and not (VISION_REPO / "CMakeLists.txt").is_file():
        raise RuntimeError(
            f"找不到视觉仓库：{SUBMODULE_VISION_REPO} 或 {SIBLING_VISION_REPO}。"
            "请先运行 `git submodule update --init --recursive` 拉取 third_party/nano-armor-vision。"
        )
    root = run("wslpath", "-a", str(ROOT), capture=True)
    vision_wsl = run("wslpath", "-a", str(VISION_REPO), capture=True) if VISION_REPO.exists() else ""
    jobs = str(args.jobs)
    with_vision = not args.no_vision
    if args.mode in ("all", "test"):
        host_test(root, vision_wsl, jobs, with_vision)
    if args.mode in ("all", "cross"):
        cross_build(root, vision_wsl, jobs, with_vision)


if __name__ == "__main__":
    main()
