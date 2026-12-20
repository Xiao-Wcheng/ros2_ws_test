import re
import runpy
from pathlib import Path


PACKAGE = Path(__file__).resolve().parents[1]


def read(relative_path):
    return (PACKAGE / relative_path).read_text(encoding="utf-8")


def test_compatibility_launch_only_includes_the_standalone_bridge():
    source = read("launch/cart_control.launch.py")
    assert "IncludeLaunchDescription" in source
    assert "bridge_only.launch.py" in source
    assert "Node(" not in source
    bridge = read("launch/bridge_only.launch.py")
    assert bridge.count("Node(") == 1
    assert 'executable="s7_plc_bridge"' in bridge
    assert '"manual_mode": True' in bridge


def test_cart_control_launch_has_no_default_motion_values():
    for path in (PACKAGE / "launch").glob("*.launch.py"):
        source = path.read_text(encoding="utf-8")
        for key in (
            "send_default_params", "forward_distance", "forward_speed",
            "horizontal_speed", "horizontal_distance", "horizontal_rebar_count",
        ):
            assert key not in source, path
        assert "remappings=" not in source, path


def test_cmd13_is_named_and_mapped_as_rebar_count():
    header = read("include/cart_control/s7_address.h")

    assert re.search(r"CMD_SET_HORIZONTAL_REBAR_COUNT\s*=\s*13;", header)
    assert re.search(
        r"CMD_SET_HORIZONTAL_REBAR_COUNT,\s*\{S7_AREA_MK,\s*0,\s*150,\s*0,\s*3,\s*4\}",
        header,
    )


def test_bridge_only_keeps_address_overrides_without_injecting_defaults():
    launch = runpy.run_path(str(PACKAGE / "launch/bridge_only.launch.py"))
    names = set(launch["ADDRESS_ARGS"])
    assert names == {
        f"cmd_{cmd}_{field}"
        for cmd in (*range(6, 16), *range(23, 27))
        for field in ("area", "db", "byte", "bit")
    }
    overrides = launch["address_overrides"]
    assert overrides({}) == {}
    assert overrides(dict.fromkeys(names, "")) == {}
    supplied = {"cmd_8_bit": "0", "cmd_13_byte": "152", "cmd_6_area": "0x83", "plc_rack": "1"}
    assert overrides(supplied) == {
        "cmd_8_bit": 0, "cmd_13_byte": 152, "cmd_6_area": 131
    }


def test_legacy_launch_only_includes_cart_control():
    source = read("launch/qt_modbus_control.launch.py")
    assert "IncludeLaunchDescription" in source
    assert "cart_control.launch.py" in source
    assert "Node(" not in source
    assert "modbus_bridge" not in read("CMakeLists.txt")
    assert not (PACKAGE / "launch/modbus_bridge.launch.py").exists()


def test_hardware_targets_are_optional_and_use_one_snap7_sdk():
    cmake = read("CMakeLists.txt")
    guards = []
    target_guards = {}
    for line in map(str.strip, cmake.splitlines()):
        if line.startswith("if("):
            guards.append(line)
        elif line.startswith("endif("):
            guards.pop()
        elif line.startswith("add_executable("):
            target_guards[line.split("(", 1)[1].split()[0]] = list(guards)
    assert re.search(r'option\(CART_BUILD_S7\s+"[^"]+"\s+ON\)', cmake)
    assert set(target_guards) == {"s7_plc_bridge", "plc_scanner", "test_plc_session"}
    for target in ("s7_plc_bridge", "plc_scanner"):
        assert target_guards[target] == ["if(CART_BUILD_S7)"]
        assert re.search(rf"target_link_libraries\({target} [^)]*Snap7::snap7\)", cmake)
    assert "third_party/snap7" in cmake
    assert "IMPORTED_NO_SONAME TRUE" in cmake
    assert 'INSTALL_RPATH "$ORIGIN/.."' in cmake
    assert "ament_add_pytest_test(" in cmake


def test_plc_scanner_does_not_claim_setpoint_registers_are_feedback():
    source = read("src/plc_scanner.cpp")

    assert "反馈寄存器 (MD)" not in source
    assert "MD80  (位置反馈)" not in source
    assert "MD80" in source and "纵移距离设定" in source
    assert "MD100" in source and "纵移速度设定" in source
    assert "MD120" in source and "横移速度设定" in source
    assert "MD150" in source and "横移钢筋根数设定" in source


def test_plc_scanner_has_read_only_motion_bit_watch_mode():
    source = read("src/plc_scanner.cpp")

    assert "--watch-motion" in source
    assert "M50.4" in source
    assert "M50.5" in source
    assert "M60.3" in source
    assert "M60.5" in source
    assert "Cli_ReadArea" in source
