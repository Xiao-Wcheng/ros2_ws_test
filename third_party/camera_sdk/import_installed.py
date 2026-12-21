#!/usr/bin/env python3
"""Copy the installed Jammy amd64 RealSense packages into this project, offline."""

from pathlib import Path
import shutil
import subprocess
import tempfile


PACKAGES = (
    "ros-humble-librealsense2",
    "ros-humble-realsense2-camera-msgs",
    "ros-humble-realsense2-camera",
)
SYSTEM = Path("/opt/ros/humble")
HERE = Path(__file__).resolve().parent


def query(*args):
    return subprocess.check_output(["dpkg-query", *args], text=True).strip()


def copy_package(package, output):
    info = query("-W", "-f=${Status} ${Architecture} ${Version}", package)
    if not info.startswith("install ok installed amd64 "):
        raise SystemExit(f"Expected an installed amd64 package: {package}")
    docs = Path("/usr/share/doc") / package
    for name in query("-L", package).splitlines():
        source = Path(name)
        if source.is_dir() and not source.is_symlink():
            continue
        if source.is_relative_to(SYSTEM):
            target = output / source.relative_to(SYSTEM)
        elif source.is_relative_to(docs):
            target = output / "share/doc" / package / source.relative_to(docs)
        else:
            raise SystemExit(f"Unexpected package file: {name}")
        if target.exists() or target.is_symlink() or not source.is_file():
            raise SystemExit(f"Unexpected or duplicate file: {name}")
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(source, target, follow_symlinks=False)
    return f"{package} {info.split()[-1]} amd64\n"


def relocate(output):
    # Keep pkg-config relocatable even if the workspace is renamed.
    pc = output / "lib/x86_64-linux-gnu/pkgconfig"
    for path in pc.glob("realsense2*.pc"):
        text = path.read_text().replace(
            "prefix=/opt/ros/humble\n", "prefix=${pcfiledir}/../../..\n")
        path.write_text(text)
    # The generated bash hooks set AMENT_CURRENT_PREFIX themselves.
    for path in output.glob("share/realsense2_camera*/local_setup.sh"):
        text = path.read_text().replace(
            '="/opt/ros/humble"',
            '="${G_ROBOT_REALSENSE_PREFIX:?Source G-Robot/setup.bash first}"')
        path.write_text(text)
    for path in output.rglob("*"):
        if path.is_symlink() and not path.resolve(strict=True).is_relative_to(output):
            raise SystemExit(f"Link outside the project: {path}")


def main():
    dest = HERE / "humble"
    if dest.exists() or dest.is_symlink():
        raise SystemExit(f"Existing SDK left untouched: {dest}")
    with tempfile.TemporaryDirectory(dir=HERE) as tmp:
        output = Path(tmp) / "humble"
        versions = [copy_package(package, output) for package in PACKAGES]
        relocate(output)
        (output / "PACKAGES.txt").write_text("".join(versions))
        output.rename(dest)
    print(f"RealSense packages copied to {dest}")


if __name__ == "__main__":
    main()
