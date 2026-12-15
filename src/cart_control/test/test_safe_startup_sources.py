from pathlib import Path


PACKAGE = Path(__file__).resolve().parents[1]


def read(relative_path):
    return (PACKAGE / relative_path).read_text(encoding="utf-8")


def test_keyboard_control_never_publishes_hidden_startup_motion_parameters():
    source = read("src/keyboard_control.cpp")

    assert "send_default_params" not in source
    assert "forward_distance" not in source
    assert "horizontal_distance" not in source
    assert "CMD_SET_FORWARD_DISTANCE" not in source
    assert "CMD_SET_FORWARD_SPEED" not in source
    assert "CMD_SET_HORIZONTAL_SPEED" not in source
    assert "CMD_SET_HORIZONTAL_REBAR_COUNT" not in source


def test_cart_control_launch_has_no_default_motion_values():
    source = read("launch/cart_control.launch.py")
    compatibility = read("launch/qt_modbus_control.launch.py")

    assert "send_default_params" not in source
    assert "forward_distance" not in source
    assert "forward_speed" not in source
    assert "horizontal_speed" not in source
    assert "horizontal_distance" not in source
    assert "400" not in source
    assert "send_default_params" not in compatibility
    assert "400" not in compatibility


def test_cmd13_is_named_and_mapped_as_rebar_count():
    header = read("include/cart_control/s7_address.h")
    bridge = read("src/s7_plc_bridge.cpp")
    launch = read("launch/bridge_only.launch.py")

    assert "CMD_SET_HORIZONTAL_REBAR_COUNT" in header
    assert "横移钢筋根数" in header
    assert "MD150" in header
    assert "dataType" in header
    assert "CMD_SET_HORIZONTAL_REBAR_COUNT" in bridge
    assert "横移钢筋根数" in launch
    assert "MD150 DWORD" in launch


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
