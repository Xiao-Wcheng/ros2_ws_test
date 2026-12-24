// Read stream metadata only. Keep this process separate from the ROS camera driver.
#include <librealsense2/rs.hpp>
#include <algorithm>
#include <cctype>
#include <iomanip>
#include <iostream>
#include <limits>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
using Profile = rs2::video_stream_profile;

std::string serial_of(const rs2::device &device) {
    return device.get_info(RS2_CAMERA_INFO_SERIAL_NUMBER);
}

rs2::device select_device(const rs2::device_list &devices, const std::string &requested) {
    std::optional<rs2::device> found;
    for (auto device : devices) {
        if (!device.supports(RS2_CAMERA_INFO_NAME)) continue;
        std::string name = device.get_info(RS2_CAMERA_INFO_NAME);
        std::transform(name.begin(), name.end(), name.begin(),
                       [](unsigned char c) { return std::toupper(c); });
        if (name != "INTEL REALSENSE D435I" && name != "REALSENSE D435I" && name != "D435I")
            continue;
        const auto serial = serial_of(device);
        if (serial.empty() || serial.find_first_not_of("0123456789") != std::string::npos)
            throw std::runtime_error("D435i 未返回有效序列号");
        if (!requested.empty() && serial != requested) continue;
        if (found) throw std::runtime_error("存在多台 D435i，请指定腕部相机序列号");
        found = device;
    }
    if (!found) throw std::runtime_error(requested.empty() ? "未检测到 D435i，请检查 USB 连接"
                                                            : "未找到指定序列号的 D435i");
    return *found;
}

Profile select_profile(const std::vector<rs2::sensor> &sensors, rs2_stream stream,
                       int index, rs2_format format, int width, int height) {
    for (const auto &sensor : sensors) {
        for (const auto &profile : sensor.get_stream_profiles()) {
            if (profile.stream_type() != stream || profile.stream_index() != index ||
                profile.format() != format || profile.fps() != 30)
                continue;
            auto video = profile.as<Profile>();
            if (video && video.width() == width && video.height() == height) return video;
        }
    }
    throw std::runtime_error("D435i 缺少所需的 30 FPS 彩色、深度或红外配置，请检查 USB 3 连接");
}

const char *distortion(rs2_distortion model) {
    switch (model) {
        case RS2_DISTORTION_NONE: return "none";
        case RS2_DISTORTION_INVERSE_BROWN_CONRADY: return "inverse_brown_conrady";
        case RS2_DISTORTION_MODIFIED_BROWN_CONRADY: return "modified_brown_conrady";
        case RS2_DISTORTION_BROWN_CONRADY: return "brown_conrady";
        default: throw std::runtime_error("无法识别 D435i 畸变模型");
    }
}

template <size_t N>
void array(std::ostream &out, const float (&values)[N]) {
    out << '[';
    for (size_t i = 0; i < N; ++i) out << (i ? "," : "") << values[i];
    out << ']';
}

void intrinsics(std::ostream &out, const char *key, const Profile &profile) {
    const auto k = profile.get_intrinsics();
    out << ",\"" << key << "\":{\"width\":" << k.width << ",\"height\":" << k.height
        << ",\"fps\":" << profile.fps() << ",\"distortion_model\":\"" << distortion(k.model)
        << "\",\"K\":[[" << k.fx << ",0," << k.ppx << "],[0," << k.fy << ',' << k.ppy
        << "],[0,0,1]],\"coeffs\":";
    array(out, k.coeffs);
    out << '}';
}

void extrinsics(std::ostream &out, const char *key, const Profile &from, const Profile &to) {
    const auto transform = from.get_extrinsics_to(to);
    out << ",\"" << key << "\":{\"rotation_column_major\":";
    array(out, transform.rotation);
    out << ",\"translation_m\":";
    array(out, transform.translation);
    out << '}';
}
}  // namespace

int main(int argc, char **argv) {
    try {
        rs2::context context;
        auto device = select_device(context.query_devices(), argc > 1 ? argv[1] : "");
        const auto sensors = device.query_sensors();
        auto rgb = select_profile(sensors, RS2_STREAM_COLOR, 0, RS2_FORMAT_RGB8, 1280, 720);
        auto depth = select_profile(sensors, RS2_STREAM_DEPTH, 0, RS2_FORMAT_Z16, 640, 480);
        auto left = select_profile(sensors, RS2_STREAM_INFRARED, 1, RS2_FORMAT_Y8, 640, 480);
        auto right = select_profile(sensors, RS2_STREAM_INFRARED, 2, RS2_FORMAT_Y8, 640, 480);
        const auto scale = device.first<rs2::depth_sensor>().get_depth_scale();
        std::ostringstream out;
        out << std::setprecision(std::numeric_limits<double>::max_digits10)
            << "{\"serial\":\"" << serial_of(device) << "\",\"depth_scale_m\":" << scale;
        intrinsics(out, "factory_rgb", rgb);
        intrinsics(out, "depth", depth);
        intrinsics(out, "left", left);
        intrinsics(out, "right", right);
        extrinsics(out, "depth_to_color", depth, rgb);
        extrinsics(out, "depth_to_ir_left", depth, left);
        extrinsics(out, "left_to_right", left, right);
        std::cout << out.str() << "}\n";
    } catch (const rs2::error &) {
        std::cerr << "读取 RealSense 出厂参数失败，请检查 USB 权限或设备占用\n";
        return 1;
    } catch (const std::exception &e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
