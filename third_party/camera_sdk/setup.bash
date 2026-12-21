# Source from Bash after the system ROS 2 Humble environment.
_grobot_camera_prepend() {
    local variable="$1" path="$2" entry result="$2"
    local -a entries
    IFS=: read -r -a entries <<< "${!variable-}"
    for entry in "${entries[@]}"; do
        if [[ -n "$entry" && "$entry" != "$path" ]]; then
            result+=":$entry"
        fi
    done
    export "$variable=$result"
}

_grobot_camera_env() {
    local prefix arch=lib/x86_64-linux-gnu python=local/lib/python3.10/dist-packages
    prefix="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/humble" && pwd -P)" || return 1
    if [[ ! -x "$prefix/lib/realsense2_camera/realsense2_camera_node" ||
          ! -f "$prefix/lib/librealsense2_camera.so" ||
          ! -f "$prefix/$arch/librealsense2.so" ||
          ! -f "$prefix/$python/realsense2_camera_msgs/__init__.py" ]]; then
        echo "Incomplete RealSense SDK at $prefix" >&2
        return 1
    fi
    export G_ROBOT_REALSENSE_PREFIX="$prefix"
    _grobot_camera_prepend AMENT_PREFIX_PATH "$prefix"
    _grobot_camera_prepend CMAKE_PREFIX_PATH "$prefix"
    _grobot_camera_prepend LD_LIBRARY_PATH "$prefix/$arch"
    _grobot_camera_prepend LD_LIBRARY_PATH "$prefix/lib"
    _grobot_camera_prepend PKG_CONFIG_PATH "$prefix/$arch/pkgconfig"
    _grobot_camera_prepend PYTHONPATH "$prefix/$python"
    _grobot_camera_prepend PATH "$prefix/bin"
}
if ! _grobot_camera_env; then
    unset -f _grobot_camera_env _grobot_camera_prepend
    return 1
fi
unset -f _grobot_camera_env _grobot_camera_prepend
