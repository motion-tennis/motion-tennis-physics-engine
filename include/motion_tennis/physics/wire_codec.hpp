#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "motion_tennis/physics/bounded_vector.hpp"
#include "motion_tennis/physics/racket_input.hpp"

// Minimal Protobuf wire codec without external dependencies, for the messages
// the Pi node exchanges: motion.v03 (proto/motion_v03.proto, controller and
// camera) and the proposed motion.v04 (proto/motion_v04.proto, Unity).
//
// Decoding is strict and bounded: at most one 1200-byte datagram, unknown
// fields are skipped, a known field with the wrong wire type, a truncated or
// overlong value, an oversized collection or an unknown enum value is a
// counted WireError, never a crash. Encoding writes canonical bytes (fields in
// number order, zero values omitted) like the official encoders.
namespace motion_tennis::physics::wire {

inline constexpr std::size_t kMaxDatagram = 1200;
inline constexpr std::size_t kUuidSize = 16;
inline constexpr std::size_t kMaxJoints = 17;          // COCO keypoints, one person.
inline constexpr std::size_t kMaxStatusPeople = 16;

using Uuid = std::array<std::uint8_t, kUuidSize>;
using Buffer = std::array<std::uint8_t, kMaxDatagram>;
using successor::Quat;
using successor::Vec3;

enum class WireError : std::uint32_t {
    Ok, TooLarge, Malformed, WrongVersion, MissingBody, UnexpectedBody, MissingField,
    BadUuid, TooManyItems, BadEnum, Count,
};
const char* to_string(WireError error);

// ---- motion.v03 (controller and camera) ----

struct Transaction {
    std::uint32_t controller_id = 0;
    Uuid session_id{};
    std::uint64_t request_seq = 0;
};

struct ControllerInput {
    bool has_transaction = false;
    Transaction transaction;
    std::uint64_t t0_us = 0;
    std::uint64_t sample_id = 0;
    std::uint64_t capture_us = 0;      // SourceTime.value_us, controller clock.
    bool capture_timing_valid = false;
    std::uint32_t association_version = 0;
    std::uint32_t calibration_id = 0;
    Vec3 specific_force_m_s2;
    Vec3 angular_velocity_rad_s;
    bool sensor_saturated = false;
    std::uint32_t battery_millivolts = 0;
};

// TrackingState values of motion.v03.
inline constexpr std::uint32_t kTracked = 1;
inline constexpr std::uint32_t kInferred = 2;

struct Joint2D {
    std::uint32_t coco_joint_index = 0;
    float x_normalized = 0.0f;
    float y_normalized = 0.0f;
    float score = 0.0f;
    std::uint32_t state = 0;
};

struct SkeletonFrame {
    std::uint64_t frame_id = 0;
    std::uint32_t person_id = 0;
    std::uint64_t capture_us = 0;      // Camera host clock, unmapped.
    std::uint32_t image_width = 0;
    std::uint32_t image_height = 0;
    std::uint32_t calibration_id = 0;
    std::uint32_t state = 0;
    BoundedVector<Joint2D, kMaxJoints> joints;
};

struct FrameStatus {
    std::uint64_t frame_id = 0;
    BoundedVector<std::uint32_t, kMaxStatusPeople> person_ids;
    std::uint64_t frames_dropped_total = 0;
    bool camera_ready = false;
};

// Outcome and CueKind values of motion.v03.
enum class Outcome : std::uint32_t {
    Unspecified, Hit, Miss, InvalidInput, TrackingUnavailable, StaleInput, StateConflict,
    Timeout, Overloaded, InternalError,
};
enum class CueKind : std::uint32_t { None, Hit, Miss, Fault };

struct Cue {
    CueKind kind = CueKind::None;
    std::uint64_t cue_id = 0;
    float intensity = 0.0f;
    std::uint32_t duration_ms = 0;
    bool electrical_eligible = false;
};

// The reason text is encoded from `reason` and skipped when decoding.
struct FeedbackResult {
    Transaction transaction;
    Outcome outcome = Outcome::Unspecified;
    bool committed = false;
    std::uint64_t simulation_tick = 0;
    bool has_cue = false;
    Cue cue;
    const char* reason = nullptr;
};

enum class V03Body : std::uint32_t {
    None, ControllerInput, SkeletonFrame, FrameStatus, FeedbackResult,
};

struct V03Envelope {
    std::uint32_t major = 0;
    std::uint32_t minor = 3;
    std::uint32_t sender_id = 0;
    bool has_sender_session = false;
    Uuid sender_session_id{};
    std::uint64_t message_seq = 0;
    std::uint64_t sent_time_us = 0;
    std::uint32_t clock_id = 0;
    bool has_run_id = false;
    Uuid run_id{};
    V03Body body = V03Body::None;
    ControllerInput controller_input;
    SkeletonFrame skeleton_frame;
    FrameStatus frame_status;
    FeedbackResult feedback_result;
};

// Requires version 0.3 and one of the four bodies above (others are
// UnexpectedBody). A controller_input must carry a 16-byte transaction session.
WireError decode_v03(const std::uint8_t* data, std::size_t size, V03Envelope& out);
// Returns the encoded size, or 0 if the message does not fit a datagram.
std::size_t encode_v03(const V03Envelope& envelope, Buffer& out);

// ---- motion.v04 (proposed Pi <-> Unity) ----

struct ControllerStatus {
    std::uint32_t controller_id = 0;
    std::uint32_t player_slot = 0;
    bool connected = false;
    std::uint32_t last_sample_age_ms = 0;
    float samples_per_s = 0.0f;
};

struct PiStatus {
    std::uint64_t pi_session_id = 0;
    std::uint64_t pi_time_us = 0;
    bool camera_connected = false;
    std::uint32_t camera_last_frame_age_ms = 0;
    BoundedVector<ControllerStatus, successor::kMaxControllers> controllers;
    std::uint64_t inputs_sent = 0;
    std::uint64_t results_accepted = 0;
    std::uint64_t timeouts = 0;
    std::uint64_t feedback_routed = 0;
    std::uint64_t inputs_rejected = 0;
    std::uint64_t results_rejected = 0;
    std::uint64_t replies_sent = 0;
};

enum class V04Body : std::uint32_t { None, RacketInput, InputResult, PiStatus };

struct V04Envelope {
    std::uint32_t major = 0;
    std::uint32_t minor = 4;
    std::uint64_t sender_session_id = 0;
    std::uint64_t message_seq = 0;
    V04Body body = V04Body::None;
    successor::RacketInput racket_input;
    successor::InputResult input_result;  // run_id travels in the echoed identity.
    PiStatus pi_status;
};

// Requires version 0.4 and a body. Wire enums map onto the C++ enums; an
// unspecified or unknown disposition is BadEnum, so it never completes an input.
WireError decode_v04(const std::uint8_t* data, std::size_t size, V04Envelope& out);
std::size_t encode_v04(const V04Envelope& envelope, Buffer& out);

}  // namespace motion_tennis::physics::wire
