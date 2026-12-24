"""On-demand read-only D435i probe using the project's own librealsense headers and library."""
import json
import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile


HERE = Path(__file__).resolve().parent
SDK = HERE.parents[2] / 'third_party/camera_sdk/humble'
SOURCE = HERE / 'tools/d435i_factory.cpp'


def read_factory(serial=None):
    if serial is not None and not re.fullmatch('[0-9]{6,24}', serial):
        raise ValueError('D435i 序列号必须为 6 至 24 位数字')
    lib = SDK / 'lib/x86_64-linux-gnu'
    if not (SDK / 'include/librealsense2/rs.hpp').is_file() or not (lib / 'librealsense2.so').is_file():
        raise ValueError('缺少项目随附的 RealSense SDK，请核对 third_party/camera_sdk')
    # No binary or calibration file is written to the project or the user's home.
    with tempfile.TemporaryDirectory(prefix='studio-d435i-') as folder:
        probe = Path(folder) / 'probe'
        built = subprocess.run(
            ['g++', '-std=c++17', '-I', str(SDK / 'include'), str(SOURCE), '-L', str(lib),
             '-lrealsense2', '-pthread', '-o', str(probe)],
            stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, timeout=12)
        if built.returncode:
            sys.stderr.buffer.write(built.stderr[:4096])
            raise ValueError('无法编译相机参数读取工具，请检查 g++ 和 RealSense SDK')
        env = os.environ.copy()
        env['LD_LIBRARY_PATH'] = os.pathsep.join(filter(None, (str(lib), env.get('LD_LIBRARY_PATH'))))
        result = subprocess.run([str(probe)] + ([serial] if serial else []), env=env,
                                stdin=subprocess.DEVNULL, capture_output=True, timeout=5)
    if result.returncode:
        message = result.stderr.decode('utf8', 'replace').strip().splitlines()
        raise ValueError(message[-1][:180] if message else 'D435i 参数读取工具异常退出')
    data = json.loads(result.stdout)
    actual = data.get('serial') if isinstance(data, dict) else None
    if (not isinstance(actual, str) or not re.fullmatch('[0-9]{6,24}', actual)
            or (serial and serial != actual)):
        raise ValueError('D435i 序列号无效或与所选相机不符')
    return data


def main(args):
    try:
        if len(args) > 1:
            raise ValueError('只允许指定一台 D435i 的序列号')
        payload = read_factory(*args)
        print(json.dumps(payload, allow_nan=False))
        return
    except subprocess.TimeoutExpired:
        reason = '读取 D435i 出厂参数超时'
    except FileNotFoundError:
        reason = '缺少相机参数读取工具，请检查 g++'
    except OSError:
        reason = '无法运行 D435i 参数读取工具，请检查本机安装和权限'
    except ValueError as error:
        reason = str(error)
    print(json.dumps({'error': reason}, ensure_ascii=False))


if __name__ == '__main__':
    main(sys.argv[1:])
