// Command-line entry point of the Pi node; see docs/integration-test.md.
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <string>

#include "motion_tennis/physics/pi_node.hpp"

using motion_tennis::physics::successor::ControllerConfig;
using motion_tennis::physics::successor::NodeConfig;
using motion_tennis::physics::successor::PiNode;
using motion_tennis::physics::successor::parse_controller_config;

namespace {

volatile std::sig_atomic_t stop_requested = 0;
void on_signal(int) { stop_requested = 1; }

constexpr const char* kUsage =
    "Usage: pi_node [options]\n"
    "  --unity-host HOST        Unity laptop address (default 127.0.0.1)\n"
    "  --unity-port PORT        Unity racket_input port (default 41050)\n"
    "  --unity-listen-port PORT Pi port for input_result (default 41051)\n"
    "  --controller-port PORT   Pi port for controller_input (default 41000)\n"
    "  --camera-port PORT       Pi port for skeleton_frame/frame_status (default 41020)\n"
    "  --bind HOST              Local bind address (default 0.0.0.0)\n"
    "  --controller ID:SLOT:PERSON:HAND  Repeatable, HAND R or L, PERSON 0 = no camera\n"
    "                           (default 1:1:1:R)\n"
    "  --result-timeout-ms MS   Pi timeout for a Unity result (default 40)\n"
    "  --cue-cutoff-ms MS       Best-effort Pi cue cutoff (default 40)\n"
    "  --shoulder-width-m M     Calibrated shoulder width (default 0.40)\n"
    "  --grip-forward-m M       Constant grip depth in front of the body (default 0.35)\n"
    "  --journal FILE.csv       One CSV row per answered sample (test only)\n"
    "  --duration-s S           Stop after S seconds (default: run until Ctrl+C)\n"
    "  --quiet                  No per-second summary line\n";

bool parse_port(const char* text, std::uint16_t& out) {
    char* end = nullptr;
    const long value = std::strtol(text, &end, 10);
    if (end == text || *end != '\0' || value < 0 || value > 65535) return false;
    out = static_cast<std::uint16_t>(value);
    return true;
}

bool parse_double(const char* text, double& out) {
    char* end = nullptr;
    out = std::strtod(text, &end);
    return end != text && *end == '\0' && out >= 0.0;
}

std::uint64_t monotonic_us() {
    timespec ts{};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<std::uint64_t>(ts.tv_sec) * 1000000u +
           static_cast<std::uint64_t>(ts.tv_nsec) / 1000u;
}

}  // namespace

int main(int argc, char** argv) {
    NodeConfig config;
    double duration_s = 0.0;
    bool quiet = false;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        const char* value = i + 1 < argc ? argv[i + 1] : nullptr;
        bool ok = value != nullptr;
        double number = 0.0;
        if (arg == "--help" || arg == "-h") {
            std::fputs(kUsage, stdout);
            return 0;
        } else if (arg == "--quiet") {
            quiet = true;
            continue;
        } else if (!ok) {
        } else if (arg == "--unity-host") {
            config.unity_host = value;
        } else if (arg == "--unity-port") {
            ok = parse_port(value, config.unity_port);
        } else if (arg == "--unity-listen-port") {
            ok = parse_port(value, config.unity_listen_port);
        } else if (arg == "--controller-port") {
            ok = parse_port(value, config.controller_port);
        } else if (arg == "--camera-port") {
            ok = parse_port(value, config.camera_port);
        } else if (arg == "--bind") {
            config.bind_host = value;
        } else if (arg == "--controller") {
            ControllerConfig controller;
            ok = parse_controller_config(value, controller) &&
                 config.controllers.push_back(controller);
        } else if (arg == "--result-timeout-ms") {
            ok = parse_double(value, number);
            config.router.result_timeout_us = static_cast<std::uint64_t>(number * 1000.0);
        } else if (arg == "--cue-cutoff-ms") {
            ok = parse_double(value, number);
            config.router.feedback_expiry_us = static_cast<std::uint64_t>(number * 1000.0);
        } else if (arg == "--shoulder-width-m") {
            ok = parse_double(value, number) && number > 0.0;
            config.fusion.shoulder_width_m = static_cast<float>(number);
        } else if (arg == "--grip-forward-m") {
            ok = parse_double(value, number);
            config.fusion.grip_forward_m = static_cast<float>(number);
        } else if (arg == "--journal") {
            config.journal_path = value;
        } else if (arg == "--duration-s") {
            ok = parse_double(value, duration_s);
        } else {
            ok = false;
        }
        if (!ok) {
            std::fprintf(stderr, "Invalid or unknown option %s\n\n%s", arg.c_str(), kUsage);
            return 2;
        }
        ++i;
    }
    if (config.controllers.empty()) config.controllers.push_back({1, 1, 1, true});

    PiNode node(config);
    std::string error;
    if (!node.open(error)) {
        std::fprintf(stderr, "pi_node: %s\n", error.c_str());
        return 1;
    }
    std::signal(SIGINT, on_signal);
    std::signal(SIGTERM, on_signal);
    std::printf("pi_node: pi_session=%016llx controllers UDP %u, camera UDP %u, "
                "results UDP %u -> Unity %s:%u\n",
                static_cast<unsigned long long>(node.pi_session_id()), node.controller_port(),
                node.camera_port(), node.unity_listen_port(), config.unity_host.c_str(),
                config.unity_port);
    for (const auto& c : config.controllers) {
        std::printf("pi_node: controller %u -> slot %u, camera person %u, %s hand\n",
                    c.controller_id, c.player_slot, c.person_id, c.right_handed ? "right" : "left");
    }
    std::fflush(stdout);

    const std::uint64_t start = monotonic_us();
    const auto end = start + static_cast<std::uint64_t>(duration_s * 1e6);
    std::uint64_t next_print = start + 1000000;
    while (stop_requested == 0 && (duration_s <= 0.0 || monotonic_us() < end)) {
        node.poll_once(2);
        const auto now = monotonic_us();
        if (!quiet && now >= next_print) {
            std::printf("[%5.1f s] %s\n", static_cast<double>(now - start) / 1e6,
                        node.summary().c_str());
            std::fflush(stdout);
            next_print += 1000000;
        }
    }
    node.stop();  // Stop admitting samples; answer every open sample once.
    std::printf("pi_node: final %s\n", node.summary().c_str());
    return 0;
}
