// Codec checks for the dependency-free Protobuf codec (motion.v03 controller and
// camera messages, proposed motion.v04 Unity messages). Golden bytes were
// produced by the official Python protobuf 7.36 (SerializeToString with
// deterministic=True) from proto/motion_v03.proto and proto/motion_v04.proto.
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "motion_tennis/physics/wire_codec.hpp"

using namespace motion_tennis::physics;
using namespace motion_tennis::physics::wire;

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

std::vector<std::uint8_t> hex(const char* text) {
    std::vector<std::uint8_t> out;
    for (std::size_t i = 0; text[i] != '\0' && text[i + 1] != '\0'; i += 2) {
        out.push_back(static_cast<std::uint8_t>(std::stoul(std::string(text + i, 2), nullptr, 16)));
    }
    return out;
}

Uuid counting_uuid() {
    Uuid id{};
    for (std::size_t i = 0; i < id.size(); ++i) id[i] = static_cast<std::uint8_t>(i + 1);
    return id;
}

constexpr const char* kGoldenControllerInput =
    "1003180122100102030405060708090a0b0c0d0e0f10282a30959aef3a3801421000000000000000000000"
    "000000000000a2014e0a16080112100102030405060708090a0b0c0d0e0f10182a1090e5ee3a182a220e08"
    "a8ddee3a100118032088272801420f0d0000803e1500001c411d000000bf4a0a150000c0bf1d0000404050"
    "01";
constexpr const char* kGoldenFeedbackHit =
    "100318642210aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa280730e7073802421000000000000000000000000000"
    "000000da012e0a16080112100102030405060708090a0b0c0d0e0f10182a1001180148d209520d08011005"
    "1d3333333f201e2801";
constexpr const char* kGoldenFeedbackTimeout =
    "100318642210aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa280830e8073802da01200a1608011210010203040506"
    "0708090a0b0c0d0e0f10182b10075a046c617465";
constexpr const char* kGoldenSkeleton =
    "100318142803aa0150084d10011a0308b32b30800538e003480152130805159a99193f1dcdcccc3e256666"
    "663f28015213080615cdcccc3e1dcdcccc3e256666663f28015213080a159a99993e1dcdcc4c3e25666666"
    "3f2801";
constexpr const char* kGoldenFrameStatus = "100318142804b2010c084d12040102ac0218092001";
constexpr const char* kGoldenInputResult =
    "100418aba1e2b3c5c60420055a310a17080110ef9baf05180120838404282a302a38014001480110031"
    "8aba1e2b3c5c60420d8042802300938d80440014801";

V03Envelope feedback_envelope(std::uint64_t seq, Outcome outcome) {
    V03Envelope e;
    e.sender_id = 100;
    e.has_sender_session = true;
    e.sender_session_id.fill(0xaa);
    e.message_seq = seq;
    e.clock_id = 2;
    e.body = V03Body::FeedbackResult;
    e.feedback_result.transaction = {1, counting_uuid(), 0};
    e.feedback_result.outcome = outcome;
    return e;
}

successor::RacketInput sample_input() {
    successor::RacketInput in;
    in.identity = {1, 0xabcdef, 1, 0x10203, 42, 42, 1, 1, 1};
    in.timing = {123449000, 5000000, 5000100, 77, 1};
    in.pose = {{0.25f, -0.5f, -0.35f}, true, false, {0.0f, 0.7071068f, 0.0f, 0.7071068f}, true};
    in.motion = {{0.0f, -1.5f, 3.0f}, {}, false};
    in.quality = successor::InputQuality::Good;
    in.serve = {true, 3, 4990000};
    return in;
}
}  // namespace

int main() {
    test("decodes an ESP32-style controller_input encoded by the official encoder", [] {
        const auto bytes = hex(kGoldenControllerInput);
        V03Envelope e;
        CHECK(decode_v03(bytes.data(), bytes.size(), e) == WireError::Ok);
        CHECK(e.body == V03Body::ControllerInput && e.sender_id == 1 && e.message_seq == 42);
        CHECK(e.has_run_id && e.run_id == Uuid{} && e.sent_time_us == 123456789);
        const auto& in = e.controller_input;
        CHECK(in.transaction.controller_id == 1 && in.transaction.request_seq == 42);
        CHECK(in.transaction.session_id == counting_uuid());
        CHECK(in.t0_us == 123450000 && in.sample_id == 42);
        CHECK(in.capture_us == 123449000 && in.capture_timing_valid);
        CHECK(in.specific_force_m_s2.x == 0.25f && in.specific_force_m_s2.y == 9.75f);
        CHECK(in.specific_force_m_s2.z == -0.5f && in.angular_velocity_rad_s.x == 0.0f);
        CHECK(in.angular_velocity_rad_s.y == -1.5f && in.angular_velocity_rad_s.z == 3.0f);
        CHECK(in.sensor_saturated);
    });

    test("encodes feedback_result byte-identical to the official encoder", [] {
        auto hit = feedback_envelope(7, Outcome::Hit);
        hit.sent_time_us = 999;
        hit.has_run_id = true;
        hit.feedback_result.transaction.request_seq = 42;
        hit.feedback_result.committed = true;
        hit.feedback_result.simulation_tick = 1234;
        hit.feedback_result.has_cue = true;
        hit.feedback_result.cue = {CueKind::Hit, 5, 0.7f, 30, true};
        Buffer buffer;
        auto size = encode_v03(hit, buffer);
        const auto golden_hit = hex(kGoldenFeedbackHit);
        CHECK(size == golden_hit.size() && std::memcmp(buffer.data(), golden_hit.data(), size) == 0);

        auto timeout = feedback_envelope(8, Outcome::Timeout);
        timeout.sent_time_us = 1000;
        timeout.feedback_result.transaction.request_seq = 43;
        timeout.feedback_result.reason = "late";
        size = encode_v03(timeout, buffer);
        const auto golden_timeout = hex(kGoldenFeedbackTimeout);
        CHECK(size == golden_timeout.size() &&
              std::memcmp(buffer.data(), golden_timeout.data(), size) == 0);

        V03Envelope back;
        CHECK(decode_v03(golden_hit.data(), golden_hit.size(), back) == WireError::Ok);
        CHECK(back.body == V03Body::FeedbackResult && back.feedback_result.outcome == Outcome::Hit);
        CHECK(back.feedback_result.has_cue && back.feedback_result.cue.cue_id == 5);
        CHECK(back.feedback_result.cue.electrical_eligible && back.feedback_result.committed);
    });

    test("decodes skeleton_frame and packed frame_status from the official encoder", [] {
        const auto bytes = hex(kGoldenSkeleton);
        V03Envelope e;
        CHECK(decode_v03(bytes.data(), bytes.size(), e) == WireError::Ok);
        CHECK(e.body == V03Body::SkeletonFrame);
        const auto& frame = e.skeleton_frame;
        CHECK(frame.frame_id == 77 && frame.person_id == 1 && frame.capture_us == 5555);
        CHECK(frame.image_width == 640 && frame.image_height == 480 && frame.joints.size() == 3);
        CHECK(frame.joints[2].coco_joint_index == 10 && frame.joints[2].x_normalized == 0.3f);
        Buffer buffer;
        const auto size = encode_v03(e, buffer);
        CHECK(size == bytes.size() && std::memcmp(buffer.data(), bytes.data(), size) == 0);

        const auto status_bytes = hex(kGoldenFrameStatus);
        CHECK(decode_v03(status_bytes.data(), status_bytes.size(), e) == WireError::Ok);
        CHECK(e.body == V03Body::FrameStatus && e.frame_status.person_ids.size() == 3);
        CHECK(e.frame_status.person_ids[2] == 300 && e.frame_status.frames_dropped_total == 9);
        CHECK(e.frame_status.camera_ready);
        const auto status_size = encode_v03(e, buffer);
        CHECK(status_size == status_bytes.size() &&
              std::memcmp(buffer.data(), status_bytes.data(), status_size) == 0);
    });

    test("v0.4 input_result matches the official encoder and maps enums", [] {
        const auto bytes = hex(kGoldenInputResult);
        V04Envelope e;
        CHECK(decode_v04(bytes.data(), bytes.size(), e) == WireError::Ok);
        CHECK(e.body == V04Body::InputResult && e.sender_session_id == 0x1234567890ab);
        const auto& r = e.input_result;
        CHECK(r.run_id == 1 && r.pi_session_id == 0xabcdef && r.controller_id == 1);
        CHECK(r.controller_boot_session == 0x10203 && r.request_sequence == 42);
        CHECK(r.sample_id == 42 && r.player_slot == 1 && r.association_version == 1);
        CHECK(r.gesture_id == 3 && r.unity_tick == 600 && r.contact_id == 9);
        CHECK(r.disposition == successor::InputDisposition::Hit);
        CHECK(r.serve == successor::ServeDisposition::Used && r.feedback_eligible);
        // The C++ result has no calibration_id, so re-encoding differs only there.
        Buffer buffer;
        CHECK(encode_v04(e, buffer) == bytes.size() - 2);
    });

    test("v0.4 racket_input and pi_status round-trip", [] {
        V04Envelope e;
        e.sender_session_id = 99;
        e.message_seq = 1;
        e.body = V04Body::RacketInput;
        e.racket_input = sample_input();
        Buffer buffer;
        const auto size = encode_v04(e, buffer);
        CHECK(size > 0 && size < 200);
        V04Envelope back;
        CHECK(decode_v04(buffer.data(), size, back) == WireError::Ok);
        const auto& a = e.racket_input;
        const auto& b = back.racket_input;
        CHECK(back.body == V04Body::RacketInput && back.sender_session_id == 99);
        CHECK(b.identity.controller_boot_session == a.identity.controller_boot_session);
        CHECK(b.identity.calibration_id == 1 && b.timing.camera_frame_id == 77);
        CHECK(b.pose.grip_position_m.z == -0.35f && b.pose.position_valid && !b.pose.depth_measured);
        CHECK(b.pose.orientation.y == a.pose.orientation.y && b.pose.orientation.x == 0.0f);
        CHECK(b.quality == successor::InputQuality::Good && b.serve.candidate);
        CHECK(b.serve.gesture_id == 3 && b.serve.onset_pi_us == 4990000);
        CHECK(successor::validate(b) == successor::InputCheck::Ok);

        e.body = V04Body::PiStatus;
        e.pi_status.pi_session_id = 99;
        e.pi_status.camera_connected = true;
        for (std::uint32_t id = 1; id <= 4; ++id) {
            e.pi_status.controllers.push_back({id, id, id % 2 == 1, 3, 199.5f});
        }
        e.pi_status.timeouts = 12;
        const auto status_size = encode_v04(e, buffer);
        CHECK(decode_v04(buffer.data(), status_size, back) == WireError::Ok);
        CHECK(back.body == V04Body::PiStatus && back.pi_status.controllers.size() == 4);
        CHECK(back.pi_status.controllers[3].samples_per_s == 199.5f);
        CHECK(!back.pi_status.controllers[3].connected && back.pi_status.timeouts == 12);
    });

    test("malformed and unexpected input returns a counted reason (F-06)", [] {
        V03Envelope e;
        V04Envelope r;
        const auto good = hex(kGoldenControllerInput);
        // Every truncation is rejected without reading out of bounds.
        int truncated_errors = 0;
        for (std::size_t n = 0; n < good.size(); ++n) {
            truncated_errors += decode_v03(good.data(), n, e) != WireError::Ok ? 1 : 0;
        }
        CHECK(truncated_errors == static_cast<int>(good.size()));
        std::vector<std::uint8_t> big(kMaxDatagram + 1, 0);
        CHECK(decode_v03(big.data(), big.size(), e) == WireError::TooLarge);
        const std::uint8_t wrong_version[] = {0x10, 0x04, 0xa2, 0x01, 0x00};
        CHECK(decode_v03(wrong_version, sizeof(wrong_version), e) == WireError::WrongVersion);
        const std::uint8_t no_body[] = {0x10, 0x03};
        CHECK(decode_v03(no_body, sizeof(no_body), e) == WireError::MissingBody);
        const std::uint8_t hello[] = {0x10, 0x03, 0xc2, 0x02, 0x00};  // Field 40.
        CHECK(decode_v03(hello, sizeof(hello), e) == WireError::UnexpectedBody);
        // controller_input without a transaction cannot be answered.
        const std::uint8_t no_tx[] = {0x10, 0x03, 0xa2, 0x01, 0x02, 0x18, 0x05};
        CHECK(decode_v03(no_tx, sizeof(no_tx), e) == WireError::MissingField);
        const std::uint8_t short_uuid[] = {0x10, 0x03, 0x22, 0x02, 0x01, 0x02};
        CHECK(decode_v03(short_uuid, sizeof(short_uuid), e) == WireError::BadUuid);
        const std::uint8_t wrong_type[] = {0x15, 0x03, 0x00, 0x00, 0x00};  // minor as fixed32.
        CHECK(decode_v03(wrong_type, sizeof(wrong_type), e) == WireError::Malformed);
        const std::uint8_t overlong[] = {0x10, 0xff, 0xff, 0xff, 0xff, 0xff,
                                         0xff, 0xff, 0xff, 0xff, 0x7f};
        CHECK(decode_v03(overlong, sizeof(overlong), e) == WireError::Malformed);
        const std::uint8_t group[] = {0x0b, 0x0c};
        CHECK(decode_v03(group, sizeof(group), e) == WireError::Malformed);
        // Unknown fields of every wire type are skipped.
        auto unknown = hex(kGoldenFrameStatus);
        const std::uint8_t extra[] = {0xf8, 0x07, 0x01, 0xf9, 0x07, 1, 2, 3, 4, 5, 6, 7, 8,
                                      0xfa, 0x07, 0x01, 0x00, 0xfd, 0x07, 1, 2, 3, 4};
        unknown.insert(unknown.end(), std::begin(extra), std::end(extra));
        CHECK(decode_v03(unknown.data(), unknown.size(), e) == WireError::Ok);

        // 18 joints (empty Joint2D messages) exceed the 17 COCO joints.
        std::vector<std::uint8_t> many = {0x10, 0x03, 0xaa, 0x01, 36};
        for (int i = 0; i < 18; ++i) many.insert(many.end(), {0x52, 0x00});
        CHECK(decode_v03(many.data(), many.size(), e) == WireError::TooManyItems);
        many[4] = 34;
        many.resize(many.size() - 2);
        CHECK(decode_v03(many.data(), many.size(), e) == WireError::Ok);
        CHECK(e.skeleton_frame.joints.size() == kMaxJoints);

        // v0.4: unspecified or unknown disposition never completes an input.
        auto result = hex(kGoldenInputResult);
        CHECK(decode_v04(result.data(), result.size(), r) == WireError::Ok);
        for (std::size_t i = 0; i + 1 < result.size(); ++i) {
            if (result[i] == 0x28 && result[i + 1] == 0x02) {  // disposition = HIT
                result[i + 1] = 0x09;
                break;
            }
        }
        CHECK(decode_v04(result.data(), result.size(), r) == WireError::BadEnum);
        const std::uint8_t empty_result[] = {0x10, 0x04, 0x5a, 0x00};
        CHECK(decode_v04(empty_result, sizeof(empty_result), r) == WireError::BadEnum);
        const std::uint8_t v3_bytes[] = {0x10, 0x03, 0x5a, 0x00};
        CHECK(decode_v04(v3_bytes, sizeof(v3_bytes), r) == WireError::WrongVersion);
    });

    test("random and bit-flipped datagrams never crash the decoders", [] {
        std::uint32_t state = 12345;
        const auto next = [&state] {
            state = state * 1664525u + 1013904223u;
            return state >> 24;
        };
        std::vector<std::vector<std::uint8_t>> seeds = {
            hex(kGoldenControllerInput), hex(kGoldenSkeleton), hex(kGoldenInputResult),
            hex(kGoldenFeedbackHit), hex(kGoldenFrameStatus)};
        int decoded = 0;
        V03Envelope e;
        V04Envelope r;
        for (int round = 0; round < 20000; ++round) {
            auto data = seeds[static_cast<std::size_t>(round) % seeds.size()];
            const int flips = 1 + static_cast<int>(next() % 4);
            for (int f = 0; f < flips; ++f) {
                data[next() % data.size()] ^= static_cast<std::uint8_t>(1u << (next() % 8));
            }
            if (round % 7 == 0) {
                data.resize(next() % 64);
                for (auto& byte : data) byte = static_cast<std::uint8_t>(next());
            }
            decoded += decode_v03(data.data(), data.size(), e) == WireError::Ok ? 1 : 0;
            decoded += decode_v04(data.data(), data.size(), r) == WireError::Ok ? 1 : 0;
        }
        CHECK(decoded > 0);  // Reached here without a crash; some flips stay valid.
    });

    std::printf("%d/%d wire codec checks passed\n", cases - failed_cases, cases);
    return failed_cases == 0 ? 0 : 1;
}
