"""使用本地 Nano OpenCV 依赖和 musl 工具链交叉编译算法负载程序。"""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess

ROOT = Path(__file__).resolve().parents[1]
DISTRO = "Ubuntu-22.04"


def wsl(*args):
    subprocess.run(["wsl", "-d", DISTRO, "--exec", *map(str, args)], check=True)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--build-dir',type=Path,default=ROOT/'build/nano-algorithms')
    parser.add_argument('--cpu',choices=('generic','c906fdv'),default='generic')
    args=parser.parse_args()
    build_dir=args.build_dir.resolve()
    dependencies = ROOT / "build/nano-opencv"
    tree = json.loads((dependencies / "header-source-tree.json").read_text(encoding="utf-8"))
    for entry in tree:
        path = dependencies / "headers" / entry["path"].split("/include/", 1)[1]
        data = path.read_bytes()
        actual = hashlib.sha1(b"blob " + str(len(data)).encode() + b"\0" + data).hexdigest()
        if actual != entry["sha"]:
            raise RuntimeError("OpenCV header checksum mismatch: " + str(path))
    result = subprocess.run(["wsl", "-d", DISTRO, "--exec", "wslpath", "-a", str(ROOT)],
                            check=True, capture_output=True)
    root = result.stdout.decode("utf-8").strip()
    result=subprocess.run(['wsl','-d',DISTRO,'--exec','wslpath','-a',str(build_dir)],
                          check=True,capture_output=True)
    target=result.stdout.decode('utf-8').strip()
    compiler = json.loads((ROOT / "config/toolchain.json").read_text(encoding="utf-8-sig"))["compiler"]
    compiler = compiler.removesuffix("gcc") + "g++"
    result=subprocess.run(['wsl','-d',DISTRO,'--exec','printenv','HOME'],check=True,capture_output=True)
    cache=result.stdout.decode('utf-8').strip()+'/.cache'
    wsl('mkdir','-p',cache)
    alias = cache+"/drone-nano-opencv-" + hashlib.sha256(str(ROOT).encode()).hexdigest()[:12]
    wsl("ln", "-sfn", root + "/build/nano-opencv", alias)
    wsl("cp", "-r", "/usr/include/nlohmann/.", alias + "/headers/nlohmann")
    modules = ["core", "imgproc", "calib3d", "imgcodecs"]
    config = 'set(OpenCV_FOUND TRUE)\nset(OpenCV_VERSION "4.9.0")\n'
    config += f'set(OpenCV_INCLUDE_DIRS "{alias}/headers")\n'
    config += 'set(OpenCV_LIBS ' + " ".join(f'"{alias}/lib/libopencv_{m}.so.409"' for m in modules) + ')\n'
    (dependencies / "OpenCVConfig.cmake").write_text(config, encoding="utf-8")
    flags='-I'+alias+'/headers'+(' -mcpu='+args.cpu if args.cpu!='generic' else '')
    wsl("cmake", "-S", root + "/simulation/companion", "-B", target,
        "-DCMAKE_SYSTEM_NAME=Linux", "-DCMAKE_SYSTEM_PROCESSOR=riscv64",
        "-DCMAKE_CXX_COMPILER=" + compiler, "-DCMAKE_BUILD_TYPE=Release",
        "-DCOMPANION_BUILD_RUNNER=OFF", "-DCOMPANION_BUILD_TESTS=OFF",
        "-DCOMPANION_WITH_OPENCV=ON", "-DCOMPANION_BUILD_LOAD_TEST=ON",
        "-DOpenCV_DIR=" + alias, "-DCMAKE_CXX_FLAGS="+flags,
        "-DCMAKE_EXE_LINKER_FLAGS=-Wl,-rpath-link," + alias + "/lib")
    wsl("cmake", "--build", target, "--target", "algorithm_load_test", "-j", "4")
    wsl("file", target+"/algorithm_load_test")
    binary=build_dir/'algorithm_load_test'
    (build_dir/'build-manifest.json').write_text(json.dumps(dict(compiler=compiler,cpu=args.cpu,
        cxx_flags=flags,binary_sha256=hashlib.sha256(binary.read_bytes()).hexdigest()),indent=2),encoding='utf-8')


if __name__ == "__main__":
    main()
