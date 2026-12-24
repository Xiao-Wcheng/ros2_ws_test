#!/usr/bin/env python3
"""Export the Ubuntu x86_64 research Studio distribution from a working G-Robot."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import platform
import shutil
import subprocess
import sys
import tempfile

from sanitize_release import sanitize

WS = Path(__file__).resolve().parents[1]
DATA = Path.home() / '.local/share/G-Robot'
# Pin the source distribution before selecting the inference files.
UPSTREAM = '86db3b186e570e430f19d20e6ed4ee2557a0bc3ae8d2e7254b724e747c4bbf27'
OMIT = {'.gitkeep', '.git', '.gitignore', '.gitattributes', '.gitmodules', '.DS_Store', '__pycache__',
        '.pytest_cache', '.ruff_cache', '.mypy_cache', '.venv', '.cache', '.vscode',
        '.idea', 'node_modules', 'Thumbs.db', '.coverage', '.env'}
SUFFIXES = ('.pyc', '.pyo', '.log', '.tmp', '.swp', '~', '.bag', '.db3', '.mcap',
            '.pem', '.key', '.pt', '.safetensors', '.engine', '.bak')


def digest(p):
    result = hashlib.sha256()
    with p.open('rb') as stream:
        for chunk in iter(lambda: stream.read(2**20), b''):
            result.update(chunk)
    return result.hexdigest()


def inventory(root, name):
    dest = root / name
    with dest.open('x', encoding='utf-8') as file:
        for p in sorted(root.rglob('*')):
            rel = p.relative_to(root).as_posix()
            if p.is_symlink() and (p.readlink().is_absolute() or
                                  not p.resolve(strict=True).is_relative_to(root)):
                raise ValueError(f'Non-portable link: {rel}')
            if p == dest or p.is_dir():
                continue
            if not p.is_file() or any(c in rel for c in ('\n', '\r', '\\')):
                raise ValueError(f'Unsupported path: {rel}')
            file.write(f'{digest(p)}  {rel}\n')
    return digest(dest)


def export_code(root):
    def ignore(directory, names):
        rel = Path(directory).relative_to(WS)
        extra = set()
        if rel == Path('tools'):
            extra.update(('export_delivery.py', 'sanitize_release.py'))
        if rel == Path('src/system/robot_hmi/config'):
            # Only the reviewed blank configuration and instructions are portable.
            extra.update(set(names) - {'pose_calibration.example.json', 'README.md'})
        if rel in (Path('docs/calibration'), Path('src/perception/robot_calibration/config')):
            extra.update(names)
        if rel.parts[:1] in (('docs',), ('src',), ('tools',)):
            extra.update({'build', 'install', 'log', 'logs', 'symlink_install_manifest.txt',
                          'install_manifest.txt', 'CMakeFiles', 'CMakeCache.txt', 'Testing'})
        if rel == Path('third_party/snap7/build'):
            extra.add('temp')
        return extra | {n for n in names if n in OMIT or n.startswith('._')
                        or n.endswith(SUFFIXES + ('.onnx', '.onnx.data', '.pth', '.o'))}

    for name in ('README.md', '交付说明.md', 'setup.bash', 'build_real.sh', 'start_studio.sh'):
        shutil.copy2(WS / name, root / name)
    for name in ('docs', 'src', 'tools', 'third_party'):
        shutil.copytree(WS / name, root / name, symlinks=True, ignore=ignore)
    for p in root.rglob('*'):
        if p.is_symlink() and (p.readlink().is_absolute() or
                              not p.resolve(strict=True).is_relative_to(root)):
            raise ValueError(f'Unsafe link: {p}')
    sanitize(root)
    # An ignored file or a placeholder must not recreate an unused module.
    for folder in ('docs', 'src', 'tools'):
        for base, _, _ in os.walk(root / folder, topdown=False):
            if not any(Path(base).iterdir()):
                Path(base).rmdir()
    for p in (root / 'third_party/camera_sdk/README.md', root / 'README.md'):
        p.write_text(p.read_text().replace(' xiao 主机', '目标主机'))
    for name in ('d435i_factory.py', 'tools/d435i_factory.cpp', 'config/pose_calibration.example.json'):
        if not (root / 'src/system/robot_hmi' / name).is_file():
            raise FileNotFoundError(name)
    for name in ('arm_sdk/lib/linux_x86_64/libapi_cpp.so', 'camera_sdk/humble/lib/librealsense2_camera.so',
                 'camera_sdk/humble/include/librealsense2/rs.hpp',
                 'camera_sdk/humble/lib/x86_64-linux-gnu/librealsense2.so',
                 'camera_sdk/humble/lib/realsense2_camera/realsense2_camera_node',
                 'snap7/build/bin/linux/libsnap7.so', 'YDLidar-SDK/CMakeLists.txt'):
        if not (root / 'third_party' / name).is_file():
            raise FileNotFoundError(name)


def export_rebarpose(runtime):
    orig = DATA / 'rebarpose/package'
    manifest = orig / 'SHA256SUMS'
    if digest(manifest) != UPSTREAM or (orig.parent / 'approved.sha256').read_text().strip() != UPSTREAM:
        raise ValueError('Unexpected RebarPose release. Review upstream before changing the pin.')
    approved = {name: sha for sha, name in
                (line.split('  ', 1) for line in manifest.read_text().splitlines())}
    package = runtime / 'rebarpose/package'
    files = ['LICENSE', 'sample_sha256.json', 'run.py', 'models/sha256.json',
             'models/two_class.onnx', 'models/single_class.onnx',
             'models/local_conv.onnx', 'models/foundationstereo.onnx']
    files += [name for name in approved if name.startswith('licenses/') or
              (name.startswith('src/') and name.endswith('.py'))]
    for name in files:
        p = orig / name
        if p.resolve(strict=True) != p or digest(p) != approved[name]:
            raise ValueError(f'Invalid RebarPose file {name}')
        dest = package / name
        dest.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(p, dest)
        if digest(dest) != approved[name]:
            raise ValueError(f'Copy verification failed: {name}')
    # Only one-way digests for checking reused example geometry. Never copy
    # images, calibration records or validation outputs into the release.
    guards = []
    for group in ('sample', 'sample_2'):
        row = {name: approved[group + '/' + name] for name in
               ('rgb.png', 'left_ir.png', 'right_ir.png', 'geometry.json')}
        meta = orig / group / 'geometry.json'
        if meta.resolve(strict=True) != meta or digest(meta) != row['geometry.json']:
            raise ValueError('Reference geometry checksum mismatch')
        t = json.loads(meta.read_bytes())['T_B_C']
        row['T_B_C'] = hashlib.sha256(json.dumps(
            t, separators=(',', ':'), allow_nan=False).encode()).hexdigest()
        guards.append(row)
    (package / 'scene_guards.json').write_text(json.dumps(guards, indent=2) + '\n')
    key = inventory(package, 'SHA256SUMS')
    (package.parent / 'approved.sha256').write_text(key + '\n')


def export_python(runtime):
    venv = DATA / 'vision-runtime-gpu'
    exe = (venv / 'bin/python').resolve(strict=True)
    base = exe.parents[1]
    if not base.is_relative_to((DATA / 'rebarpose/managed').resolve()) or exe.name != 'python3.11':
        raise ValueError('Expected the project managed standalone CPython 3.11')
    target = runtime / venv.name
    (target / 'bin').mkdir(parents=True)
    shutil.copyfile(exe, target / 'bin/python')
    (target / 'bin/python').chmod(0o755)
    std = Path('lib/python3.11')
    skip = shutil.ignore_patterns('__pycache__', '*.pyc', '*.pyo', 'site-packages',
                                  'config-3.11-*', 'idlelib', 'ensurepip', 'test', 'tests')
    shutil.copytree(base / std, target / std, ignore=skip, symlinks=True)
    for p in (base / 'lib').glob('libpython*.so*'):
        shutil.copy2(p, target / 'lib' / p.name, follow_symlinks=False)
    # Standalone CPython records the prefix at its original install time.
    for p in (target / std).glob('_sysconfigdata*.py'):
        old = str(base)
        text = p.read_text().replace(old, '@G_ROBOT_PYTHON@')
        text += ('\nimport sys as _sys\n'
                 'for _k, _v in build_time_vars.items():\n'
                 '    if isinstance(_v, str):\n'
                 '        build_time_vars[_k] = _v.replace("@G_ROBOT_PYTHON@", _sys.base_prefix)\n')
        p.write_text(text)
    site = std / 'site-packages'
    shutil.copytree(venv / site, target / site, symlinks=True,
                    ignore=shutil.ignore_patterns('__pycache__', '*.pyc', '*.pyo',
                                                  'direct_url.json', 'tests', 'test', '.cache'))
    # ONNX Runtime includes three unrelated classroom models.
    examples = target / site / 'onnxruntime/datasets'
    if examples.is_dir() and not examples.is_symlink():
        shutil.rmtree(examples)
    for p in target.rglob('*'):
        if not p.is_symlink():
            p.chmod(0o755 if p.is_dir() or p.stat().st_mode & 0o111 else 0o644)
    subprocess.run([str(target / 'bin/python'), '-IB', '-c',
                    'import onnx, onnxruntime, numpy, cv2, PIL, sys, sysconfig; '
                    'assert sys.prefix == sys.argv[1] == sysconfig.get_config_var("prefix"); '
                    'print(sys.version.split()[0], onnxruntime.__version__)',
                    str(target)], check=True, env={'PATH': '/usr/bin:/bin', 'LANG': 'C.UTF-8'})


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('destination', type=Path, help='New G-Robot directory outside the source tree')
    out = parser.parse_args().destination.expanduser().absolute()
    if (out.name != 'G-Robot' or out.is_symlink() or out.exists() or out.resolve().is_relative_to(WS)
            or out.resolve().is_relative_to(DATA.resolve())):
        parser.error('Choose a new directory named G-Robot outside the source and model trees')
    if (sys.platform, platform.machine()) != ('linux', 'x86_64'):
        parser.error('Run on the configured Linux x86_64 build host')
    out.parent.mkdir(parents=True, exist_ok=True)
    out = out.parent.resolve() / out.name
    with tempfile.TemporaryDirectory(prefix='.export-', dir=out.parent) as temp:
        root = Path(temp) / 'G-Robot'
        root.mkdir()
        export_code(root)
        runtime = root / 'runtime'
        runtime.mkdir()
        (runtime / 'COLCON_IGNORE').touch()
        export_rebarpose(runtime)
        export_python(runtime)
        print('Manifest', inventory(root, 'DELIVERY.sha256'), flush=True)
        if out.exists() or out.is_symlink():
            raise FileExistsError(out)
        root.rename(out)
    print('Ready', out)


if __name__ == '__main__':
    main()
