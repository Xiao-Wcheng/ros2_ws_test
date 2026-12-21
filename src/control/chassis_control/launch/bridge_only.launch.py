"""Start only the S7 PLC bridge. Omitted address fields use the C++ map."""

ADDRESS_ARGS = tuple(
    f"cmd_{cmd}_{field}"
    for cmd in (*range(6, 16), *range(23, 27))
    for field in ("area", "db", "byte", "bit")
)


def address_overrides(arguments):
    """Forward only supplied fields, preserving explicit zero overrides."""
    overrides = {}
    for name in ADDRESS_ARGS:
        value = arguments.get(name, "").strip()
        if value:
            overrides[name] = int(value, 16 if value.lower().startswith("0x") else 10)
    return overrides


def _start_bridge(context):
    from pathlib import Path
    from launch_ros.actions import Node

    args = context.launch_configurations
    params = {
        "manual_mode": True,
        "plc_ip": args["plc_ip"],
        "plc_rack": int(args["plc_rack"]),
        "plc_slot": int(args["plc_slot"]),
        "completion_poll_ms": int(args["completion_poll_ms"]),
        "motion_timeout_sec": float(args["motion_timeout_sec"]),
        **address_overrides(args),
    }
    binding_file = args.get("binding_config", "").strip()
    parameters = [params]
    if binding_file:
        path = Path(binding_file).expanduser().resolve(strict=True)
        if not path.is_file():
            raise ValueError("Expected a binding parameter file")
        parameters.insert(0, str(path))
    return [Node(
        package="chassis_control",
        executable="s7_plc_bridge",
        name="s7_plc_bridge",
        parameters=parameters,
        output="screen",
        emulate_tty=True,
    )]


def generate_launch_description():
    from launch import LaunchDescription
    from launch.actions import DeclareLaunchArgument, OpaqueFunction

    return LaunchDescription([
        DeclareLaunchArgument("binding_config", default_value="",
                              description="Optional shared bridge binding YAML. Default disabled."),
        DeclareLaunchArgument("plc_ip", default_value="192.168.1.1"),
        DeclareLaunchArgument("plc_rack", default_value="0"),
        DeclareLaunchArgument("plc_slot", default_value="1"),
        DeclareLaunchArgument("completion_poll_ms", default_value="100"),
        DeclareLaunchArgument("motion_timeout_sec", default_value="100.0"),
        *(DeclareLaunchArgument(name, default_value="", description="Optional S7 address override")
          for name in ADDRESS_ARGS),
        OpaqueFunction(function=_start_bridge),
    ])
