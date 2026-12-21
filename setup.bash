# Use: source /home/xiao/G-Robot/setup.bash
# This only selects dependencies and any built workspace. It starts no nodes.
if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
    echo 'Use source setup.bash in a Bash shell.' >&2
    exit 1
fi

_grobot_setup_workspace() {
    local workspace
    local -
    set +u
    workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)" || return 1
    source /opt/ros/humble/setup.bash || return 1
    if [[ -f "$workspace/install/local_setup.bash" ]]; then
        source "$workspace/install/local_setup.bash" || return 1
    fi
    if [[ -d "$workspace/third_party/camera_sdk/humble" ]]; then
        source "$workspace/third_party/camera_sdk/setup.bash" || return 1
    fi
}
if ! _grobot_setup_workspace; then
    unset -f _grobot_setup_workspace
    return 1
fi
unset -f _grobot_setup_workspace
