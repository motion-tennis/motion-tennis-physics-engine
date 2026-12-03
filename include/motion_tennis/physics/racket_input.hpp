#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>

#include "motion_tennis/physics/bounded_vector.hpp"

// Proposed v0.4 model of the ADR 0014 successor path (physics sub-team
// proposal 2026-12-02, to be confirmed with the game team; not centrally
// agreed). Unity owns the ball and ball-racket contact; the Pi sends one
// racket_input per controller sample with a body-local grip pose and a serve
// observation, receives an input_result and routes eligible feedback once to
// the originating controller. The wire form is proto/motion_v04.proto and the
// codec is wire_codec.hpp; nothing here decides hits.
namespace motion_tennis::physics::successor {

inline constexpr std::size_t kMaxControllers = 4;
// 200 Hz x 50 ms = 10 inputs in flight per controller; 16 matches the ESP32
// pending table and leaves margin for jitter.
inline constexpr std::size_t kPendingPerController = 16;
inline constexpr std::size_t kMaxPending = kMaxControllers * kPendingPerController;
inline constexpr std::size_t kTraceCapacity = 64;
inline constexpr std::uint32_t kMinPlayerSlot = 1;
inline constexpr std::uint32_t kMaxPlayerSlot = 4;
inline constexpr double kQuaternionNormTolerance = 1e-3;
// Pi-side defaults. Without a Pi/ESP32 clock map the Pi measures from its own
// receive time, so the cue cutoff is only a best-effort early cut; the ESP32
// enforces the hard 50 ms expiry on its own clock. 40 ms leaves about 10 ms
// for the Wi-Fi uplink and downlink, so a TIMEOUT reply still reaches the
// controller before its own expiry.
inline constexpr std::uint64_t kDefaultFeedbackExpiryUs = 40000;
inline constexpr std::uint64_t kDefaultResultTimeoutUs = 40000;

struct Vec3 {
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
};

// Normalized [x,y,z,w], active local-to-target rotation (coordinates-and-time).
struct Quat {
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
    float w = 1.0f;
};

// Good: IMU orientation and a fresh camera grip position. ImuOnly: no fresh
// camera position (position_valid is false). SensorSaturated: the controller
// flagged saturation; values are sent unchanged and Unity decides.
enum class InputQuality : std::uint32_t { Unspecified, Good, ImuOnly, SensorSaturated };

// Identifiers use 0 as "unset".
struct InputIdentity {
    std::uint64_t run_id = 0;
    std::uint64_t pi_session_id = 0;
    std::uint32_t controller_id = 0;
    std::uint64_t controller_boot_session = 0;
    std::uint64_t request_sequence = 0;
    std::uint64_t sample_id = 0;
    std::uint32_t player_slot = 0;
    std::uint32_t association_version = 0;
    std::uint32_t calibration_id = 0;
};

// No clock map exists between Pi, ESP32 and camera: the IMU time stays in the
// controller clock and the Pi times are Pi receive/fusion times.
struct InputTiming {
    std::uint64_t imu_source_time_us = 0;  // ESP32 clock, unmapped.
    std::uint64_t capture_pi_us = 0;       // Pi receive time of the sample.
    std::uint64_t fusion_pi_us = 0;
    std::uint64_t camera_frame_id = 0;     // 0 if no camera frame was used.
    std::uint32_t camera_person_id = 0;
};

// Body-local frame: origin between the shoulders of the calibrated player,
// x right, y up, z forward (metres). Depth z is not measured: it is a
// calibrated constant and depth_measured stays false.
struct RacketPose {
    Vec3 grip_position_m;
    bool position_valid = false;
    bool depth_measured = false;
    Quat orientation;
    bool orientation_valid = false;
};

struct RacketMotion {
    Vec3 angular_velocity_rad_s;
    Vec3 linear_velocity_m_s;
    bool linear_velocity_valid = false;
};

// An observation, not an instruction to serve: Unity decides its use.
struct ServeObservation {
    bool candidate = false;
    std::uint32_t gesture_id = 0;   // Nonzero exactly when candidate.
    std::uint64_t onset_pi_us = 0;  // Pi time the gesture started.
};

struct RacketInput {
    InputIdentity identity;
    InputTiming timing;
    RacketPose pose;
    RacketMotion motion;
    InputQuality quality = InputQuality::Unspecified;
    ServeObservation serve;
};

enum class InputCheck : std::uint32_t {
    Ok, MissingIdentity, SlotOutOfRange, MissingCalibration, NonFiniteValue,
    NonNormalizedQuaternion, InvalidTiming, QualityUnspecified, InvalidServeObservation, Count,
};

// Pure check; any result other than Ok must never produce hit feedback. A
// camera-less sample (position_valid false) is still a valid input.
InputCheck validate(const RacketInput& input);

// Assigns session-scoped gesture IDs from a per-sample detector boolean (the
// placeholder detector lives in fusion.hpp). The ID stays the same while the candidate
// continues and changes only after the candidate ended (rearm).
enum class GestureCode : std::uint32_t {
    Ok, ControllerCapacity, BootSessionMismatch, IdsExhausted, Count,
};

struct GestureResult {
    GestureCode code = GestureCode::Ok;
    ServeObservation observation;  // No candidate unless code is Ok.
};

class ServeGestureTracker {
public:
    // first_gesture_id lets tests start near the end of the ID range.
    explicit ServeGestureTracker(std::uint32_t first_gesture_id = 1)
        : next_gesture_id_(first_gesture_id) {}

    // The first sample of a controller confirms its boot session. Samples from
    // any other boot session are rejected without changing state; only
    // on_controller_restart advances the boot session.
    GestureResult observe(std::uint32_t controller_id, std::uint64_t boot_session,
                          bool detector_candidate, std::uint64_t now_pi_us);
    void on_controller_restart(std::uint32_t controller_id, std::uint64_t boot_session);
    void reset();  // Pi session restart: forget controllers and gesture IDs.
    std::uint64_t rejections(GestureCode code) const {
        return rejections_[static_cast<std::size_t>(code)];
    }

private:
    struct Slot {
        bool used = false;
        std::uint32_t controller_id = 0;
        std::uint64_t boot_session = 0;
        bool active = false;
        std::uint32_t gesture_id = 0;
        std::uint64_t onset_pi_us = 0;
    };
    GestureResult reject(GestureCode code);

    std::array<Slot, kMaxControllers> slots_{};
    std::uint32_t next_gesture_id_ = 1;  // 0 means the ID range is exhausted.
    std::array<std::uint64_t, static_cast<std::size_t>(GestureCode::Count)> rejections_{};
};

enum class InputDisposition : std::uint32_t {
    AppliedNoContact, Hit, CompletedMiss, InvalidInput, TechnicalFailure, Count,
};
enum class ServeDisposition : std::uint32_t {
    NotSupplied, Used, IrrelevantPhase, WrongServer, Stale, Duplicate, Count,
};

// Echoes the full correlation identity of the racket_input it answers.
struct InputResult {
    std::uint64_t run_id = 0;
    std::uint64_t pi_session_id = 0;
    std::uint32_t controller_id = 0;
    std::uint64_t controller_boot_session = 0;
    std::uint64_t request_sequence = 0;
    std::uint64_t sample_id = 0;
    std::uint32_t player_slot = 0;
    std::uint32_t association_version = 0;
    std::uint32_t gesture_id = 0;
    std::uint64_t unity_session_id = 0;
    std::uint64_t unity_tick = 0;
    InputDisposition disposition = InputDisposition::TechnicalFailure;
    std::uint64_t contact_id = 0;    // Only for Hit; 0 otherwise.
    std::uint64_t contact_tick = 0;  // Only for Hit; 0 otherwise.
    ServeDisposition serve = ServeDisposition::NotSupplied;
    bool feedback_eligible = false;  // Only meaningful for Hit and CompletedMiss.
};

enum class CueKind : std::uint32_t { Hit, CompletedMiss };

struct FeedbackCommand {
    std::uint32_t controller_id = 0;
    std::uint64_t controller_boot_session = 0;
    std::uint64_t request_sequence = 0;
    std::uint64_t sample_id = 0;
    std::uint64_t contact_id = 0;
    CueKind cue = CueKind::Hit;
    // Absolute Pi time; the dispatcher must not actuate at or after it.
    std::uint64_t deadline_pi_us = 0;
};

// Pending inputs completed without a result (timeout or retirement), reported
// so the caller can still answer each controller sample exactly once.
using InputList = BoundedVector<InputIdentity, kMaxPending>;

// One code per outcome so trace records and counters are unambiguous.
enum class RouteCode : std::uint32_t {
    Accepted,
    // Local input rejections.
    InvalidInput, WrongPiSession, ControllerCapacity, PendingOverflow, BootSessionMismatch,
    AssociationMismatch, ReplayedInput,
    // Result rejections (pending work, if any, stays until timeout).
    NoUnitySession, OldUnitySession, UnknownController, OldBootSession, ResultNotPending,
    UnknownInput, IdentityMismatch, InvalidResult,
    // Accepted-result and lifecycle outcomes.
    DuplicateContact, FeedbackExpired, TimedOut, RetiredUnityRestart,
    RetiredControllerRestart, RetiredAssociationChange, Count,
};

enum class TraceKind : std::uint32_t {
    InputSent, InputRejected, ResultAccepted, ResultRejected, FeedbackRouted,
    LateNoFeedback, Timeout, Retired,
};

struct TraceRecord {
    TraceKind kind = TraceKind::InputSent;
    RouteCode route = RouteCode::Accepted;
    InputCheck input_check = InputCheck::Ok;  // Set for InvalidInput.
    std::uint64_t run_id = 0;
    std::uint64_t pi_session_id = 0;
    std::uint64_t unity_session_id = 0;
    std::uint32_t controller_id = 0;
    std::uint64_t controller_boot_session = 0;
    std::uint64_t request_sequence = 0;
    std::uint64_t sample_id = 0;
    std::uint32_t gesture_id = 0;
    std::uint64_t contact_id = 0;
    std::uint64_t pi_us = 0;
};

// Bounded ring: when full the oldest record is overwritten and counted lost,
// so tracing never blocks routing.
class TraceRing {
public:
    void push(const TraceRecord& record);
    BoundedVector<TraceRecord, kTraceCapacity> take();
    std::uint64_t records_lost() const { return records_lost_; }

private:
    std::array<TraceRecord, kTraceCapacity> items_{};
    std::size_t head_ = 0;
    std::size_t size_ = 0;
    std::uint64_t records_lost_ = 0;
};

// A cue is allowed only while now < t0 + feedback_expiry_us. A result arriving
// at or after t0 + result_timeout_us is a timeout, exactly as if
// poll_timeouts had run first. t0 is the Pi receive time of the sample.
struct RouterConfig {
    std::uint64_t feedback_expiry_us = kDefaultFeedbackExpiryUs;
    std::uint64_t result_timeout_us = kDefaultResultTimeoutUs;
};

// Invariant: inputs_sent == results_accepted + timeouts + retired + pending.
struct RouterCounters {
    std::uint64_t inputs_sent = 0;
    std::uint64_t inputs_rejected = 0;
    std::uint64_t results_accepted = 0;
    std::uint64_t results_rejected = 0;
    std::uint64_t applied_no_contact = 0;
    std::uint64_t hits_recorded = 0;
    std::uint64_t completed_misses = 0;
    std::uint64_t unity_invalid_inputs = 0;
    std::uint64_t unity_technical_failures = 0;
    std::uint64_t feedback_routed = 0;
    std::uint64_t late_no_feedback = 0;
    std::uint64_t duplicate_contacts = 0;
    std::uint64_t timeouts = 0;
    std::uint64_t retired = 0;
    std::array<std::uint64_t, static_cast<std::size_t>(RouteCode::Count)> by_code{};
};

struct ResultOutcome {
    RouteCode code = RouteCode::Accepted;
    std::optional<FeedbackCommand> feedback;
};

// Pi-side correlation of racket_input with Unity's input_result for one Pi
// session. It never recomputes a contact; it only matches, fences and routes.
//
// Replay fences are monotonic so they survive any bounded history:
// - per controller boot session, request_sequence must strictly increase;
// - per Unity session, a hit routes only if its contact_id exceeds every
//   contact already recorded. Assumption to confirm with Unity: contact IDs
//   strictly increase in decision order and results arrive over one ordered
//   stream. A violating hit is counted as a duplicate contact and gets no cue.
class ResultRouter {
public:
    ResultRouter(std::uint64_t run_id, std::uint64_t pi_session_id, RouterConfig config = {})
        : run_id_(run_id), pi_session_id_(pi_session_id), config_(config) {}

    // Invalid or replayed input is rejected locally and never becomes pending.
    RouteCode on_input_sent(const RacketInput& input, std::uint64_t t0_pi_us);
    ResultOutcome on_result(const InputResult& result, std::uint64_t now_pi_us);
    // Each lifecycle call appends the identities it completed to *done if given.
    std::size_t poll_timeouts(std::uint64_t now_pi_us, InputList* done = nullptr);
    // Also used for the first Unity session, which retires nothing (inputs sent
    // before it was known went to that Unity). A later new ID retires pending
    // work and resets the contact fence; repeating the current ID changes nothing.
    void on_unity_session_restart(std::uint64_t unity_session_id, std::uint64_t now_pi_us,
                                  InputList* done = nullptr);
    // Same-ID calls are idempotent; otherwise pending work is retired.
    void on_controller_restart(std::uint32_t controller_id, std::uint64_t boot_session,
                               std::uint64_t now_pi_us, InputList* done = nullptr);
    void on_association_change(std::uint32_t controller_id, std::uint32_t player_slot,
                               std::uint32_t association_version, std::uint64_t now_pi_us,
                               InputList* done = nullptr);
    std::uint64_t unity_session_id() const { return unity_session_id_; }

    std::size_t pending() const;
    const RouterCounters& counters() const { return counters_; }
    TraceRing& trace() { return trace_; }

private:
    struct Pending {
        bool used = false;
        InputIdentity identity;
        std::uint32_t gesture_id = 0;
        std::uint64_t t0_pi_us = 0;
    };
    struct Controller {
        bool used = false;
        std::uint32_t controller_id = 0;
        std::uint64_t boot_session = 0;
        std::uint32_t player_slot = 0;
        std::uint32_t association_version = 0;
        std::uint64_t highest_request_sequence = 0;
        std::array<Pending, kPendingPerController> pending{};
    };

    Controller* find(std::uint32_t controller_id);
    ResultOutcome reject_result(RouteCode code, const InputResult& result, std::uint64_t now);
    void retire(Controller& controller, RouteCode reason, std::uint64_t now, InputList* done);
    void record(TraceKind kind, RouteCode route, const Pending& pending,
                std::uint64_t contact_id, std::uint64_t now,
                InputCheck check = InputCheck::Ok);

    std::uint64_t run_id_ = 0;
    std::uint64_t pi_session_id_ = 0;
    RouterConfig config_;
    std::uint64_t unity_session_id_ = 0;
    std::uint64_t highest_contact_id_ = 0;
    std::array<Controller, kMaxControllers> controllers_{};
    RouterCounters counters_;
    TraceRing trace_;
};

}  // namespace motion_tennis::physics::successor
