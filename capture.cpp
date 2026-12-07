// Read-only RGB-D capture. stdout is a binary stream, stderr is for diagnostics.
#include <librealsense2/rs.hpp>
#include <csignal>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <stdexcept>
#include <string>

namespace {
volatile std::sig_atomic_t interrupted = 0;

void request_stop(int) {
    interrupted = 1;
}

void write_bytes(const void *data, std::size_t size) {
    std::cout.write(static_cast<const char *>(data), size);
    if (!std::cout) throw std::runtime_error("RGB-D output pipe closed");
}

void write_string(const std::string &value) {
    const auto size = static_cast<uint32_t>(value.size());
    write_bytes(&size, sizeof(size));
    write_bytes(value.data(), size);
}
}

int main(int argc, char **argv) {
    try {
        if (argc > 3) throw std::runtime_error("Usage: capture --list | [frames] [librealsense-serial]");
        const bool list_only = argc == 2 && std::string(argv[1]) == "--list";
        const unsigned long limit = argc > 1 && !list_only ? std::stoul(argv[1]) : 0;
        std::signal(SIGTERM, request_stop);
        std::signal(SIGINT, request_stop);
        std::cerr << "RGB-D: creating librealsense context\n";
        rs2::context context;
        std::cerr << "RGB-D: enumerating USB camera\n";
        const auto devices = context.query_devices();
        if (devices.size() == 0) throw std::runtime_error("librealsense found no RealSense devices");
        std::string serial = argc > 2 ? argv[2] : "";
        bool listed = false;
        for (const auto &device : devices) {
            const std::string candidate = device.get_info(RS2_CAMERA_INFO_SERIAL_NUMBER);
            std::cerr << "RGB-D: librealsense device "
                      << device.get_info(RS2_CAMERA_INFO_NAME) << ", SDK serial " << candidate << '\n';
            if (argc < 3 && devices.size() == 1) serial = candidate;
            listed = listed || candidate == serial;
        }
        if (list_only) return EXIT_SUCCESS;
        if (serial.empty())
            throw std::runtime_error("Specify the librealsense serial when more than one device is present");
        if (!listed) throw std::runtime_error("Selected serial was not reported by librealsense");

        rs2::pipeline pipe(context);
        rs2::config config;
        config.enable_device(serial);
        config.enable_stream(RS2_STREAM_COLOR, 640, 480, RS2_FORMAT_RGB8, 30);
        config.enable_stream(RS2_STREAM_DEPTH, 640, 480, RS2_FORMAT_Z16, 30);
        if (interrupted) return EXIT_FAILURE;
        std::cerr << "RGB-D: opening 640x480 RGB8 + Z16 at 30 FPS\n";
        auto active = pipe.start(config);
        if (interrupted) return EXIT_FAILURE;
        std::cerr << "RGB-D: streams opened; waiting for synchronized frames\n";
        const auto device = active.get_device();
        const auto color_profile = active.get_stream(RS2_STREAM_COLOR).as<rs2::video_stream_profile>();
        const auto depth_profile = active.get_stream(RS2_STREAM_DEPTH).as<rs2::video_stream_profile>();
        const auto extrinsics = depth_profile.get_extrinsics_to(color_profile);
        const uint32_t dimensions[] = {static_cast<uint32_t>(color_profile.width()),
                                       static_cast<uint32_t>(color_profile.height()),
                                       static_cast<uint32_t>(depth_profile.width()),
                                       static_cast<uint32_t>(depth_profile.height())};
        static_assert(sizeof(rs2::vertex) == 3 * sizeof(float), "unexpected vertex layout");
        static_assert(sizeof(rs2::texture_coordinate) == 2 * sizeof(float), "unexpected texture layout");

        write_bytes("G1RGBD01", 8);
        write_bytes(dimensions, sizeof(dimensions));
        write_string(device.get_info(RS2_CAMERA_INFO_NAME));
        write_string(device.get_info(RS2_CAMERA_INFO_SERIAL_NUMBER));
        write_bytes(extrinsics.rotation, sizeof(extrinsics.rotation));
        write_bytes(extrinsics.translation, sizeof(extrinsics.translation));
        std::cout.flush();

        rs2::pointcloud cloud;
        uint64_t last_rgb = 0, last_depth = 0;
        unsigned int good = 0;
        for (unsigned long sent = 0; !interrupted && (limit == 0 || sent < limit);) {
            const auto frames = pipe.wait_for_frames(5000);
            const auto rgb = frames.get_color_frame();
            const auto depth = frames.get_depth_frame();
            if (!rgb || !depth || rgb.get_frame_number() == last_rgb ||
                depth.get_frame_number() == last_depth) continue;
            last_rgb = rgb.get_frame_number();
            last_depth = depth.get_frame_number();
            const auto skew = rgb.get_timestamp() - depth.get_timestamp();
            if (rgb.get_frame_timestamp_domain() == depth.get_frame_timestamp_domain() &&
                (skew < -34.0 || skew > 34.0)) continue;
            // Allow auto-exposure to settle and limit inference traffic to about 5 Hz.
            if (++good <= 30 || good % 6 != 0) continue;
            if (sent == 0) std::cerr << "RGB-D: synchronized frames received\n";

            cloud.map_to(rgb);
            const auto points = cloud.calculate(depth);
            const auto count = static_cast<std::size_t>(dimensions[2]) * dimensions[3];
            if (points.size() != count) throw std::runtime_error("Unexpected point cloud size");
            const double timestamp = rgb.get_timestamp();
            write_bytes(&timestamp, sizeof(timestamp));
            const auto *pixels = static_cast<const char *>(rgb.get_data());
            for (uint32_t row = 0; row < dimensions[1]; ++row)
                write_bytes(pixels + row * rgb.get_stride_in_bytes(), dimensions[0] * 3);
            write_bytes(points.get_vertices(), count * sizeof(rs2::vertex));
            write_bytes(points.get_texture_coordinates(), count * sizeof(rs2::texture_coordinate));
            std::cout.flush();
            ++sent;
        }
        if (interrupted) return EXIT_FAILURE;
    } catch (const std::exception &error) {
        std::cerr << "RGB-D: " << error.what() << '\n';
        return EXIT_FAILURE;
    }
}
