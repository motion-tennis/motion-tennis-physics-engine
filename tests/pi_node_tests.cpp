// Fusion checks and an in-process loopback test of the Pi node: a fake
// controller and a fake Unity, both written with our codec, exchange real UDP
// datagrams with a PiNode on 127.0.0.1. Host-only evidence; it does not measure
// Pi 3 timing, Wi-Fi behaviour or the real ESP32 and Unity counterparts.
#include <arpa/inet.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <map>
#include <optional>
#include <thread>
#include <vector>

#include "motion_tennis/physics/fusion.hpp"
#include "motion_tennis/physics/pi_node.hpp"
#include "motion_tennis/physics/wire_codec.hpp"

using namespace motion_tennis::physics::successor;
namespace wire = motion_tennis::physics::wire;

namespace {
int failures = 0;
int cases = 0;
int failed_cases = 0;
#define CHECK(value) do { if (!(value)) { ++failures; std::printf("FAIL line %d: %s\n", __LINE__, #value); } } while (false)

template <typename Function> void test(const char* name, Function function) {
    const int before = failures;
    ++cases;
    function();
    failed_cases += before == failures ? 0 : 1;
    std::printf("[%s] %s\n", before == failures ? "PASS" : "FAIL", name);
}

bool near(float a, float b, float tolerance = 1e-3f) { return std::fabs(a - b) <= tolerance; }

// ---- Small UDP endpoint on 127.0.0.1 ----
class Udp {
public:
    Udp() {
        fd_ = ::socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK, 0);
        sockaddr_in addr{};
        addr.sin_family = AF_INET;
        addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        ::bind(fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr));
        socklen_t length = sizeof(addr);
        ::getsockname(fd_, reinterpret_cast<sockaddr*>(&addr), &length);
        port_ = ntohs(addr.sin_port);
    }
    ~Udp() { ::close(fd_); }
    Udp(const Udp&) = delete;
    Udp& operator=(const Udp&) = delete;
    std::uint16_t port() const { return port_; }
    void send(std::uint16_t port, const std::uint8_t* data, std::size_t size) const {
        sockaddr_in to{};
        to.sin_family = AF_INET;
        to.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        to.sin_port = htons(port);
        ::sendto(fd_, data, size, 0, reinterpret_cast<sockaddr*>(&to), sizeof(to));
    }
    std::optional<std::vector<std::uint8_t>> receive() const {
        std::vector<std::uint8_t> data(2048);
        const ssize_t n = ::recv(fd_, data.data(), data.size(), 0);
        if (n < 0) return std::nullopt;
        data.resize(static_cast<std::size_t>(n));
        return data;
    }

private:
    int fd_ = -1;
    std::uint16_t port_ = 0;
};

// Runs the node loop for about ms milliseconds.
void pump(PiNode& node, int ms) {
    const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(ms);
    do {
        node.poll_once(1);
    } while (std::chrono::steady_clock::now() < end);
}

// ---- Fake controller (ESP32 firmware behaviour) ----
struct FakeController {
    Udp socket;
    std::uint32_t id = 1;
    wire::Uuid session{};
    std::map<std::uint64_t, std::vector<wire::FeedbackResult>> replies;

    explicit FakeController(std::uint32_t controller_id, std::uint8_t seed) : id(controller_id) {
        for (std::size_t i = 0; i < session.size(); ++i) {
            session[i] = static_cast<std::uint8_t>(seed + i);
        }
    }
    void send_sample(std::uint16_t node_port, std::uint64_t seq, wire::Vec3 accel = {0, 9.81f, 0}) {
        wire::V03Envelope e;
        e.sender_id = id;
        e.has_sender_session = true;
        e.sender_session_id = session;
        e.message_seq = seq;
        e.has_run_id = true;
        e.body = wire::V03Body::ControllerInput;
        auto& in = e.controller_input;
        in.has_transaction = true;
        in.transaction = {id, session, seq};
        in.t0_us = 1000000 + seq * 5000;
        in.sample_id = seq;
        in.capture_us = in.t0_us - 200;
        in.capture_timing_valid = true;
        in.specific_force_m_s2 = accel;
        wire::Buffer buffer;
        const auto size = wire::encode_v03(e, buffer);
        socket.send(node_port, buffer.data(), size);
    }
    void collect() {
        while (auto data = socket.receive()) {
            wire::V03Envelope e;
            if (wire::decode_v03(data->data(), data->size(), e) != wire::WireError::Ok ||
                e.body != wire::V03Body::FeedbackResult) {
                continue;
            }
            // Same check as the firmware: only replies for this boot session.
            const auto& fb = e.feedback_result;
            if (fb.transaction.controller_id != id || fb.transaction.session_id != session) continue;
            replies[fb.transaction.request_seq].push_back(fb);
        }
    }
    const wire::FeedbackResult* only_reply(std::uint64_t seq) const {
        const auto it = replies.find(seq);
        return it != replies.end() && it->second.size() == 1 ? &it->second[0] : nullptr;
    }
};

// ---- Fake Unity ----
struct FakeUnity {
    Udp socket;
    std::uint64_t session = 0x5151;
    std::uint64_t tick = 100;
    std::uint64_t seq = 0;
    std::vector<RacketInput> inputs;
    std::vector<wire::PiStatus> statuses;

    void collect() {
        while (auto data = socket.receive()) {
            wire::V04Envelope e;
            if (wire::decode_v04(data->data(), data->size(), e) != wire::WireError::Ok) continue;
            if (e.body == wire::V04Body::RacketInput) inputs.push_back(e.racket_input);
            if (e.body == wire::V04Body::PiStatus) statuses.push_back(e.pi_status);
        }
    }
    // The newest input with this sequence (sequences restart after a reboot).
    const RacketInput* input_for(std::uint64_t request_seq) const {
        for (auto it = inputs.rbegin(); it != inputs.rend(); ++it) {
            if (it->identity.request_sequence == request_seq) return &*it;
        }
        return nullptr;
    }
    void answer(std::uint16_t node_port, const RacketInput& in, InputDisposition disposition,
                std::uint64_t contact_id = 0, bool eligible = false) {
        wire::V04Envelope e;
        e.sender_session_id = session;
        e.message_seq = ++seq;
        e.body = wire::V04Body::InputResult;
        auto& r = e.input_result;
        const auto& id = in.identity;
        r.run_id = id.run_id;
        r.pi_session_id = id.pi_session_id;
        r.controller_id = id.controller_id;
        r.controller_boot_session = id.controller_boot_session;
        r.request_sequence = id.request_sequence;
        r.sample_id = id.sample_id;
        r.player_slot = id.player_slot;
        r.association_version = id.association_version;
        r.gesture_id = in.serve.gesture_id;
        r.serve = in.serve.candidate ? ServeDisposition::Used : ServeDisposition::NotSupplied;
        r.unity_session_id = session;
        r.unity_tick = ++tick;
        r.disposition = disposition;
        r.contact_id = contact_id;
        r.contact_tick = contact_id != 0 ? tick : 0;
        r.feedback_eligible = eligible;
        wire::Buffer buffer;
        const auto size = wire::encode_v04(e, buffer);
        socket.send(node_port, buffer.data(), size);
    }
};

NodeConfig loopback_config(std::uint16_t unity_port) {
    NodeConfig config;
    config.bind_host = "127.0.0.1";
    config.controller_port = 0;
    config.camera_port = 0;
    config.unity_listen_port = 0;
    config.unity_port = unity_port;
    config.controllers.push_back({1, 1, 1, true});
    return config;
}

// Sends one sample and returns a copy of the racket_input Unity received for it.
std::optional<RacketInput> forward(PiNode& node, FakeController& controller, FakeUnity& unity,
                           std::uint64_t seq) {
    controller.send_sample(node.controller_port(), seq);
    pump(node, 2);
    unity.collect();
    const auto* in = unity.input_for(seq);
    return in != nullptr ? std::optional<RacketInput>(*in) : std::nullopt;
}

wire::V03Envelope skeleton(std::uint64_t frame_id) {
    wire::V03Envelope e;
    e.sender_id = 20;
    e.body = wire::V03Body::SkeletonFrame;
    auto& f = e.skeleton_frame;
    f.frame_id = frame_id;
    f.person_id = 1;
    f.image_width = 640;
    f.image_height = 480;
    f.state = wire::kTracked;
    // Camera faces the player: the right shoulder appears on the image left.
    f.joints.push_back({kCocoLeftShoulder, 0.6f, 0.4f, 0.9f, wire::kTracked});
    f.joints.push_back({kCocoRightShoulder, 0.4f, 0.4f, 0.9f, wire::kTracked});
    f.joints.push_back({kCocoRightWrist, 0.3f, 0.2f, 0.9f, wire::kTracked});
    return e;
}
}  // namespace

int main() {
    test("filter initializes tilt from gravity and integrates yaw from the gyro", [] {
        OrientationFilter filter;
        filter.update({9.81f, 0.0f, 0.0f}, {}, 1000, 1.0f);  // Sensor x points up.
        CHECK(filter.valid());
        const Vec3 up = rotate(filter.orientation(), {1.0f, 0.0f, 0.0f});
        CHECK(near(up.x, 0.0f) && near(up.y, 1.0f) && near(up.z, 0.0f));

        OrientationFilter yaw;
        yaw.update({0.0f, 9.81f, 0.0f}, {}, 0, 1.0f);
        for (std::uint64_t t = 5000; t <= 1000000; t += 5000) {
            yaw.update({0.0f, 9.81f, 0.0f}, {0.0f, 1.0f, 0.0f}, t, 1.0f);  // 1 rad/s about up.
        }
        const Vec3 x = rotate(yaw.orientation(), {1.0f, 0.0f, 0.0f});
        CHECK(near(x.x, std::cos(1.0f), 0.01f) && near(x.z, -std::sin(1.0f), 0.01f));
        CHECK(near(x.y, 0.0f, 0.01f));
    });

    test("gravity correction removes tilt error without gyro input", [] {
        OrientationFilter filter;
        filter.update({0.0f, 9.81f, 0.0f}, {}, 0, 1.0f);
        // The sensor is actually tilted 30 degrees about z; gyro reports nothing.
        const float a = 30.0f * 3.14159265f / 180.0f;
        const Vec3 tilted{9.81f * std::sin(a), 9.81f * std::cos(a), 0.0f};
        for (std::uint64_t t = 5000; t <= 10000000; t += 5000) filter.update(tilted, {}, t, 1.0f);
        const Vec3 measured_up = rotate(filter.orientation(), {std::sin(a), std::cos(a), 0.0f});
        CHECK(near(measured_up.y, 1.0f, 0.01f));
    });

    test("grip position is body-local and scaled by the shoulder width", [] {
        const auto frame = skeleton(1).skeleton_frame;
        FusionConfig config;
        Vec3 grip;
        CHECK(grip_from_skeleton(frame, true, config, grip));
        CHECK(near(grip.x, 0.4f) && near(grip.y, 0.3f) && near(grip.z, -config.grip_forward_m));
        CHECK(!grip_from_skeleton(frame, false, config, grip));  // No left wrist.
        auto low = frame;
        low.joints[2].score = 0.1f;
        CHECK(!grip_from_skeleton(low, true, config, grip));
    });

    test("serve detector needs the raised racket for the hold time", [] {
        FusionConfig config;
        OrientationFilter filter;
        filter.update({9.81f, 0.0f, 0.0f}, {}, 0, 1.0f);  // Racket axis (sensor x) up.
        ServeDetector serve;
        CHECK(!serve.update(filter, 1000000, config));
        CHECK(!serve.update(filter, 1000000 + config.serve_hold_us - 1, config));
        CHECK(serve.update(filter, 1000000 + config.serve_hold_us, config));
        OrientationFilter level;
        level.update({0.0f, 9.81f, 0.0f}, {}, 0, 1.0f);
        CHECK(!serve.update(level, 2000000, config));
    });

    FakeUnity unity;
    PiNode node(loopback_config(unity.socket.port()));
    std::string error;
    const bool opened = node.open(error);
    FakeController controller(1, 0x10);

    test("node opens its UDP sockets on loopback", [&] {
        CHECK(opened && node.controller_port() != 0 && node.unity_listen_port() != 0);
    });

    test("every sample gets one reply; a hit gets exactly one eligible cue (F-04, F-07)", [&] {
        for (std::uint64_t seq = 1; seq <= 20; ++seq) {
            const auto in = forward(node, controller, unity, seq);
            CHECK(in.has_value());
            if (!in) continue;
            CHECK(in->identity.controller_id == 1 && in->identity.player_slot == 1);
            CHECK(in->pose.orientation_valid && !in->pose.position_valid);
            CHECK(in->quality == InputQuality::ImuOnly && !in->pose.depth_measured);
            if (seq == 10) {
                unity.answer(node.unity_listen_port(), *in, InputDisposition::Hit, 1, true);
            } else if (seq == 11) {  // Same contact reported again.
                unity.answer(node.unity_listen_port(), *in, InputDisposition::Hit, 1, true);
            } else if (seq == 12) {
                unity.answer(node.unity_listen_port(), *in, InputDisposition::CompletedMiss, 0,
                             true);
            } else {
                unity.answer(node.unity_listen_port(), *in, InputDisposition::AppliedNoContact);
            }
            if (seq == 5) {  // Duplicate result: no second reply.
                unity.answer(node.unity_listen_port(), *in, InputDisposition::AppliedNoContact);
            }
            pump(node, 1);
        }
        pump(node, 5);
        controller.collect();
        int eligible_hits = 0;
        for (std::uint64_t seq = 1; seq <= 20; ++seq) {
            const auto* fb = controller.only_reply(seq);
            CHECK(fb != nullptr);
            if (fb == nullptr) continue;
            const bool hit_or_miss = fb->outcome == wire::Outcome::Hit ||
                                     fb->outcome == wire::Outcome::Miss;
            CHECK(fb->committed == hit_or_miss);
            eligible_hits += fb->has_cue && fb->cue.kind == wire::CueKind::Hit &&
                                     fb->cue.electrical_eligible
                                 ? 1
                                 : 0;
        }
        CHECK(eligible_hits == 1);
        const auto* hit = controller.only_reply(10);
        CHECK(hit && hit->outcome == wire::Outcome::Hit &&
              hit->cue.cue_id == node.cue_id_base() + 1);
        CHECK(hit && hit->cue.electrical_eligible && hit->cue.duration_ms == 30);
        const auto* repeat = controller.only_reply(11);
        CHECK(repeat && repeat->outcome == wire::Outcome::Hit && !repeat->cue.electrical_eligible);
        const auto* miss = controller.only_reply(12);
        CHECK(miss && miss->outcome == wire::Outcome::Miss && miss->has_cue);
        CHECK(miss && miss->cue.kind == wire::CueKind::Miss && miss->cue.electrical_eligible);
        CHECK(miss && hit && miss->cue.cue_id != hit->cue.cue_id);
        const auto* plain = controller.only_reply(5);
        CHECK(plain && plain->outcome == wire::Outcome::Miss && !plain->has_cue);
        CHECK(node.counters().cues_hit == 1 && node.counters().cues_miss == 1);
    });

    test("a missing Unity result becomes one TIMEOUT reply; the late result is ignored", [&] {
        const auto in = forward(node, controller, unity, 21);
        CHECK(in.has_value());
        pump(node, 70);
        controller.collect();
        const auto* fb = controller.only_reply(21);
        CHECK(fb && fb->outcome == wire::Outcome::Timeout && !fb->committed && !fb->has_cue);
        if (in) {
            unity.answer(node.unity_listen_port(), *in, InputDisposition::Hit, 2, true);
        }
        pump(node, 5);
        controller.collect();
        CHECK(controller.replies[21].size() == 1 && node.counters().cues_hit == 1);
    });

    test("a fresh camera frame gives a valid body-local grip position", [&] {
        Udp camera;
        const auto frame = skeleton(5);
        wire::Buffer buffer;
        const auto size = wire::encode_v03(frame, buffer);
        camera.send(node.camera_port(), buffer.data(), size);
        pump(node, 2);
        const auto in = forward(node, controller, unity, 22);
        CHECK(in && in->pose.position_valid && in->quality == InputQuality::Good);
        CHECK(in && near(in->pose.grip_position_m.x, 0.4f) && in->timing.camera_frame_id == 5);
        if (in) {
            unity.answer(node.unity_listen_port(), *in, InputDisposition::AppliedNoContact);
        }
        pump(node, 100);  // The frame is now older than 80 ms.
        const auto old = forward(node, controller, unity, 23);
        CHECK(old && !old->pose.position_valid && old->quality == InputQuality::ImuOnly);
        if (old) {
            unity.answer(node.unity_listen_port(), *old, InputDisposition::AppliedNoContact);
        }
        pump(node, 2);
        controller.collect();
        CHECK(controller.only_reply(22) && controller.only_reply(23));
    });

    test("a Unity restart retires pending inputs with one failure reply each (F-20)", [&] {
        const auto a = forward(node, controller, unity, 24);
        const auto b = forward(node, controller, unity, 25);
        CHECK(a && b);
        unity.session = 0x6262;  // Unity restarted; it answers the next input.
        const auto c = forward(node, controller, unity, 26);
        if (c) {
            unity.answer(node.unity_listen_port(), *c, InputDisposition::AppliedNoContact);
        }
        pump(node, 3);
        const auto d = forward(node, controller, unity, 27);
        if (d) {
            unity.answer(node.unity_listen_port(), *d, InputDisposition::Hit, 1, true);
        }
        pump(node, 3);
        controller.collect();
        for (std::uint64_t seq = 24; seq <= 26; ++seq) {
            const auto* fb = controller.only_reply(seq);
            CHECK(fb && fb->outcome == wire::Outcome::InternalError && !fb->committed);
        }
        // Contact IDs restart with the new Unity session and get a fresh cue ID.
        const auto* hit = controller.only_reply(27);
        CHECK(hit && hit->outcome == wire::Outcome::Hit && hit->cue.electrical_eligible);
        CHECK(hit && hit->cue.cue_id != 1);
        CHECK(node.counters().unity_restarts == 1);
    });

    test("a repeated or older transaction key never gets a second reply (F-06, F-10)", [&] {
        controller.send_sample(node.controller_port(), 30);
        controller.send_sample(node.controller_port(), 30);  // Duplicate datagram.
        pump(node, 2);
        unity.collect();
        int forwarded = 0;
        for (const auto& in : unity.inputs) forwarded += in.identity.request_sequence == 30;
        CHECK(forwarded == 1);
        const auto* in = unity.input_for(30);
        if (in != nullptr) {
            unity.answer(node.unity_listen_port(), *in, InputDisposition::Hit, 3, true);
        }
        pump(node, 2);
        controller.send_sample(node.controller_port(), 30);  // Retry after the answer.
        controller.send_sample(node.controller_port(), 29);  // Older key: fenced too.
        pump(node, 60);
        controller.collect();
        const auto* fb = controller.only_reply(30);
        CHECK(fb && fb->outcome == wire::Outcome::Hit && fb->cue.electrical_eligible);
        CHECK(controller.replies.count(29) == 0);
        CHECK(node.counters().duplicate_inputs == 3 && node.counters().cues_hit == 3);
    });

    test("only a matching result of this Pi session can announce a Unity session (F-20)", [&] {
        const auto in = forward(node, controller, unity, 31);
        CHECK(in.has_value());
        if (!in) return;
        const auto current = unity.session;
        unity.session = 0x7373;
        auto foreign = *in;
        foreign.identity.pi_session_id += 1;  // Another Pi session.
        unity.answer(node.unity_listen_port(), foreign, InputDisposition::Hit, 1, true);
        auto unknown = *in;
        unknown.identity.request_sequence = 9999;  // No such pending input.
        unity.answer(node.unity_listen_port(), unknown, InputDisposition::Hit, 1, true);
        pump(node, 2);
        CHECK(node.counters().unity_session_unverified == 2);
        CHECK(node.counters().unity_restarts == 1 && node.open_replies() == 1);
        unity.session = current;
        unity.answer(node.unity_listen_port(), *in, InputDisposition::AppliedNoContact);
        pump(node, 2);
        controller.collect();
        const auto* fb = controller.only_reply(31);
        CHECK(fb && fb->outcome == wire::Outcome::Miss);
    });

    test("cue IDs are scoped to the Pi session, not to Unity contacts", [&] {
        PiNode other(loopback_config(unity.socket.port()));
        CHECK(node.cue_id_base() != 0 && other.cue_id_base() != node.cue_id_base());
        CHECK(node.cue_id_base() < (std::uint64_t{1} << 56));
        CHECK((node.cue_id_base() & 0xffffffffu) == 0);
    });

    test("controller restart, unknown controller and garbage are accounted (F-06)", [&] {
        const auto pending = forward(node, controller, unity, 32);
        CHECK(pending.has_value());
        FakeController rebooted(1, 0x40);  // Same ID, new boot session.
        const auto fresh = forward(node, rebooted, unity, 1);
        CHECK(fresh && pending && fresh->identity.controller_boot_session !=
                                      pending->identity.controller_boot_session);
        if (fresh) {
            unity.answer(node.unity_listen_port(), *fresh, InputDisposition::AppliedNoContact);
        }
        FakeController stranger(9, 0x70);
        stranger.send_sample(node.controller_port(), 1);
        const std::uint8_t garbage[] = {0xff, 0xff, 0xff};
        stranger.socket.send(node.controller_port(), garbage, sizeof(garbage));
        pump(node, 5);
        controller.collect();
        rebooted.collect();
        stranger.collect();
        const auto* old = controller.only_reply(32);
        CHECK(old && old->outcome == wire::Outcome::InternalError);
        CHECK(rebooted.only_reply(1) && rebooted.only_reply(1)->outcome == wire::Outcome::Miss);
        CHECK(stranger.only_reply(1) &&
              stranger.only_reply(1)->outcome == wire::Outcome::InvalidInput);
        CHECK(node.counters().controller_decode_errors == 1);
        CHECK(node.counters().controller_restarts == 1);
    });

    test("status is sent about every 100 ms and every sample is answered", [&] {
        pump(node, 120);
        unity.collect();
        CHECK(!unity.statuses.empty());
        if (!unity.statuses.empty()) {
            const auto& s = unity.statuses.back();
            CHECK(s.pi_session_id == node.pi_session_id() && s.controllers.size() == 1);
            CHECK(s.controllers[0].controller_id == 1 && s.controllers[0].player_slot == 1);
            CHECK(s.camera_connected);
            CHECK(s.inputs_sent >= 28 && s.timeouts == 1);
        }
        const auto& c = node.counters();
        CHECK(c.samples_answerable == c.replies_sent && node.open_replies() == 0);
        CHECK(c.reply_send_errors == 0 && c.internal_errors == 0);
        std::printf("  node: %s\n", node.summary().c_str());
    });

    test("stop answers every open sample once and admits no new samples", [&] {
        FakeController last(1, 0x90);  // Another boot of controller 1.
        const auto in = forward(node, last, unity, 1);
        CHECK(in.has_value() && node.open_replies() == 1);
        node.stop();
        last.collect();
        const auto* fb = last.only_reply(1);
        CHECK(fb && fb->outcome == wire::Outcome::Timeout && !fb->has_cue);
        CHECK(node.open_replies() == 0);
        last.send_sample(node.controller_port(), 2);
        pump(node, 5);
        last.collect();
        CHECK(last.replies.count(2) == 0 && node.counters().ignored_after_stop == 1);
        const auto& c = node.counters();
        CHECK(c.samples_answerable == c.replies_sent);
    });

    std::printf("%d/%d pi node checks passed\n", cases - failed_cases, cases);
    return failed_cases == 0 ? 0 : 1;
}
