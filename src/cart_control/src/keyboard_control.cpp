#include <rclcpp/rclcpp.hpp>
#include "cart_control/msg/cart_command.hpp"
#include "cart_control/s7_address.h"
#include <ncurses.h>
#include <map>

static void publishCommand(
    const rclcpp::Publisher<cart_control::msg::CartCommand>::SharedPtr& pub,
    uint8_t cmd,
    float value)
{
    auto msg = cart_control::msg::CartCommand();
    msg.cmd = cmd;
    msg.value = value;
    pub->publish(msg);
}

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = rclcpp::Node::make_shared("keyboard_control");

    auto pub = node->create_publisher<cart_control::msg::CartCommand>("/cart_command", 10);

    // 键盘节点只负责人工触发方向/绑扎命令。
    // 它绝不在启动时写入距离、速度或横移根数，避免历史测试值残留到真机任务。
    initscr();
    cbreak();
    noecho();
    keypad(stdscr, TRUE);
    nodelay(stdscr, FALSE);

    printw("========================================\n");
    printw("     智能钢筋绑扎机器人 - ROS2 键盘控制\n");
    printw("========================================\n");
    printw("  W / ↑    小车前进 (纵移前进 -> cmd=10 / M50.4)\n");
    printw("  S / ↓    小车后退 (纵移后退 -> cmd=11 / M50.5)\n");
    printw("  A / ←    小车右移 (横移后退 -> cmd=9 / M60.5)\n");
    printw("  D / →    小车左移 (横移前进 -> cmd=8 / M60.3)\n");
    printw("  B        绑扎钢筋 (cmd=6 / M62.0)\n");
    printw("  Space    历史命令 (cmd=7 / Q3.1，不能中断当前运动段)\n");
    printw("  Q        退出程序\n");
    printw("========================================\n");
    printw("\n本节点不会写入任何默认距离/速度/横移根数。\n");
    printw("自动 coverage 的距离由区域尺寸和路径规划生成。\n");
    refresh();

    std::map<int, uint8_t> keyToCmd;
    keyToCmd['w'] = CMD_VERTICAL_FWD;
    keyToCmd['W'] = CMD_VERTICAL_FWD;
    keyToCmd[KEY_UP] = CMD_VERTICAL_FWD;
    keyToCmd['s'] = CMD_VERTICAL_BWD;
    keyToCmd['S'] = CMD_VERTICAL_BWD;
    keyToCmd[KEY_DOWN] = CMD_VERTICAL_BWD;
    keyToCmd['a'] = CMD_HORIZONTAL_BWD;
    keyToCmd['A'] = CMD_HORIZONTAL_BWD;
    keyToCmd[KEY_LEFT] = CMD_HORIZONTAL_BWD;
    keyToCmd['d'] = CMD_HORIZONTAL_FWD;
    keyToCmd['D'] = CMD_HORIZONTAL_FWD;
    keyToCmd[KEY_RIGHT] = CMD_HORIZONTAL_FWD;
    keyToCmd['b'] = CMD_BINDING;
    keyToCmd['B'] = CMD_BINDING;
    keyToCmd[' '] = CMD_EMERGENCY_STOP;

    RCLCPP_INFO(node->get_logger(),
                "键盘控制节点已就绪；启动时未写入任何运动参数。");

    bool running = true;
    while (running && rclcpp::ok()) {
        int key = getch();

        auto it = keyToCmd.find(key);
        if (it != keyToCmd.end()) {
            publishCommand(pub, it->second, 0.0f);
            RCLCPP_INFO(node->get_logger(),
                        "按键触发 -> 发送命令: %s (cmd=%d)",
                        cmdName(it->second), it->second);
        } else if (key == 'q' || key == 'Q') {
            running = false;
            RCLCPP_INFO(node->get_logger(), "收到退出按键，键盘控制节点停止");
        }
    }

    endwin();
    RCLCPP_INFO(node->get_logger(), "键盘控制节点已退出");
    rclcpp::shutdown();
    return 0;
}
