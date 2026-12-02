#include "motion_tennis/physics/pi_node.hpp"

#include <arpa/inet.h>
#include <fcntl.h>
#include <netdb.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cinttypes>
#include <cstring>
#include <ctime>
#include <random>

namespace motion_tennis::physics::successor {
namespace {

using wire::Outcome;

constexpr std::uint64_t kWireMax = (std::uint64_t{1} << 56) - 1;
constexpr std::size_t kMaxJournalBuffer = 4u << 20;  // Rows beyond this are counted lost.
constexpr int kMaxDatagramsPerWake = 64;             // Per socket, keeps the loop fair.
constexpr std::uint32_t kFeedbackClockId = 2;
// Cue parameters as in the controller's tools/udp_receiver.py.
constexpr float kHitIntensity = 0.7f;
constexpr std::uint32_t kHitDurationMs = 30;
constexpr float kMissIntensity = 0.25f;
constexpr std::uint32_t kMissDurationMs = 15;
// Cue IDs: 24 random high bits per Pi start, 32-bit counter below (< 2^56).
// The controller suppresses a cue ID it applied recently, so IDs must not
// repeat across Pi restarts or Unity sessions.
constexpr int kCueCounterBits = 32;

enum Socket : int { kControllerSocket, kCameraSocket, kUnitySocket };

const char* outcome_name(Outcome outcome) {
    switch (outcome) {
        case Outcome::Unspecified: return "UNSPECIFIED";
        case Outcome::Hit: return "HIT";
        case Outcome::Miss: return "MISS";
        case Outcome::InvalidInput: return "INVALID_INPUT";
        case Outcome::TrackingUnavailable: return "TRACKING_UNAVAILABLE";
        case Outcome::StaleInput: return "STALE_INPUT";
        case Outcome::StateConflict: return "STATE_CONFLICT";
        case Outcome::Timeout: return "TIMEOUT";
        case Outcome::Overloaded: return "OVERLOADED";
        case Outcome::InternalError: return "INTERNAL_ERROR";
    }
    return "?";
}

const char* cue_name(wire::CueKind kind) {
    switch (kind) {
        case wire::CueKind::None: return "NONE";
        case wire::CueKind::Hit: return "HIT";
        case wire::CueKind::Miss: return "MISS";
        case wire::CueKind::Fault: return "FAULT";
    }
    return "?";
}

std::uint64_t random_id() {
    std::random_device device;
    std::uint64_t value = 0;
    while (value == 0) {
        value = ((std::uint64_t{device()} << 32) | device()) & kWireMax;
    }
    return value;
}

// The 16-byte controller boot session becomes a 56-bit v0.4 identifier.
std::uint64_t boot_id(const wire::Uuid& session) {
    std::uint64_t value = 0;
    for (std::size_t i = 0; i < 7; ++i) value = (value << 8) | session[i];
    return value;
}

int open_udp(const std::string& host, std::uint16_t port, std::uint16_t& bound,
             std::string& error) {
    const int fd = ::socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
    if (fd < 0) {
        error = std::string("socket: ") + std::strerror(errno);
        return -1;
    }
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(port);
    if (::inet_pton(AF_INET, host.c_str(), &addr.sin_addr) != 1) {
        error = "invalid bind address " + host;
        ::close(fd);
        return -1;
    }
    if (::bind(fd, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)) != 0) {
        error = "bind " + host + ":" + std::to_string(port) + ": " + std::strerror(errno);
        ::close(fd);
        return -1;
    }
    socklen_t length = sizeof(addr);
    ::getsockname(fd, reinterpret_cast<sockaddr*>(&addr), &length);
    bound = ntohs(addr.sin_port);
    return fd;
}

bool resolve(const std::string& host, std::uint16_t port, sockaddr_in& out) {
    addrinfo hints{};
    hints.ai_family = AF_INET;
    hints.ai_socktype = SOCK_DGRAM;
    addrinfo* result = nullptr;
    if (::getaddrinfo(host.c_str(), nullptr, &hints, &result) != 0 || result == nullptr) {
        return false;
    }
    std::memcpy(&out, result->ai_addr, sizeof(out));
    out.sin_port = htons(port);
    ::freeaddrinfo(result);
    return true;
}

}  // namespace

bool parse_controller_config(const std::string& text, ControllerConfig& out) {
    unsigned id = 0, slot = 0, person = 0;
    char hand = 0;
    int consumed = 0;
    if (std::sscanf(text.c_str(), "%u:%u:%u:%c%n", &id, &slot, &person, &hand, &consumed) != 4 ||
        static_cast<std::size_t>(consumed) != text.size()) {
        return false;
    }
    if (id == 0 || slot < kMinPlayerSlot || slot > kMaxPlayerSlot) return false;
    if (hand != 'R' && hand != 'r' && hand != 'L' && hand != 'l') return false;
    out = {id, slot, person, hand == 'R' || hand == 'r'};
    return true;
}

PiNode::PiNode(NodeConfig config)
    : config_(std::move(config)),
      pi_session_id_(random_id()),
      router_(config_.run_id, pi_session_id_, config_.router),
      cue_id_base_((random_id() >> kCueCounterBits) << kCueCounterBits) {
    // The v0.3 sender session: the Pi session ID followed by random bytes.
    std::random_device device;
    for (std::size_t i = 0; i < wire::kUuidSize; ++i) {
        pi_session_bytes_[i] = i < 8 ? static_cast<std::uint8_t>(pi_session_id_ >> (56 - 8 * i))
                                     : static_cast<std::uint8_t>(device());
    }
    for (const auto& c : config_.controllers) {
        Controller controller;
        controller.config = c;
        controllers_.push_back(controller);
    }
}

PiNode::~PiNode() {
    finish();
    for (const int fd : {controller_fd_, camera_fd_, unity_fd_}) {
        if (fd >= 0) ::close(fd);
    }
    if (journal_ != nullptr) std::fclose(journal_);
}

std::uint64_t PiNode::now_us() const {
    timespec ts{};
    ::clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<std::uint64_t>(ts.tv_sec) * 1000000u +
           static_cast<std::uint64_t>(ts.tv_nsec) / 1000u;
}

bool PiNode::open(std::string& error) {
    if (!resolve(config_.unity_host, config_.unity_port, unity_addr_)) {
        error = "cannot resolve Unity host " + config_.unity_host;
        return false;
    }
    controller_fd_ = open_udp(config_.bind_host, config_.controller_port, bound_controller_port_,
                              error);
    if (controller_fd_ < 0) return false;
    camera_fd_ = open_udp(config_.bind_host, config_.camera_port, bound_camera_port_, error);
    if (camera_fd_ < 0) return false;
    unity_fd_ = open_udp(config_.bind_host, config_.unity_listen_port, bound_unity_port_, error);
    if (unity_fd_ < 0) return false;
    if (!config_.journal_path.empty()) {
        journal_ = std::fopen(config_.journal_path.c_str(), "w");
        if (journal_ == nullptr) {
            error = "cannot open journal " + config_.journal_path;
            return false;
        }
        journal_buffer_.reserve(1u << 16);
        journal_buffer_ =
            "controller_id,request_seq,sample_id,pi_receive_us,unity_send_us,"
            "result_receive_us,reply_send_us,outcome,cue,cue_id,cue_eligible,contact_id,reason\n";
    }
    const auto now = now_us();
    next_status_us_ = now;
    next_rate_us_ = now + 1000000;
    next_journal_flush_us_ = now + config_.journal_flush_us;
    return true;
}

void PiNode::poll_once(int timeout_ms) {
    pollfd fds[3] = {{controller_fd_, POLLIN, 0}, {camera_fd_, POLLIN, 0},
                     {unity_fd_, POLLIN, 0}};
    const int ready = ::poll(fds, 3, timeout_ms);
    if (ready > 0) {
        // Unity first: results complete pending work before new samples arrive.
        if (fds[kUnitySocket].revents & POLLIN) drain(unity_fd_, kUnitySocket);
        if (fds[kCameraSocket].revents & POLLIN) drain(camera_fd_, kCameraSocket);
        if (fds[kControllerSocket].revents & POLLIN) drain(controller_fd_, kControllerSocket);
    }
    run_timers(now_us());
}

void PiNode::drain(int fd, int which) {
    // One byte more than a datagram may hold, so oversize input is detectable.
    std::array<std::uint8_t, wire::kMaxDatagram + 1> buffer;
    for (int i = 0; i < kMaxDatagramsPerWake; ++i) {
        sockaddr_in from{};
        socklen_t length = sizeof(from);
        const ssize_t n = ::recvfrom(fd, buffer.data(), buffer.size(), MSG_TRUNC,
                                     reinterpret_cast<sockaddr*>(&from), &length);
        if (n < 0) return;  // EAGAIN: drained. Other errors: retried next wake.
        const auto now = now_us();
        const auto size = static_cast<std::size_t>(n);  // Real size, even if truncated.
        if (which == kControllerSocket) on_controller_datagram(buffer.data(), size, from, now);
        if (which == kCameraSocket) on_camera_datagram(buffer.data(), size, now);
        if (which == kUnitySocket) on_unity_datagram(buffer.data(), size, now);
    }
}

PiNode::Controller* PiNode::find_controller(std::uint32_t controller_id) {
    for (auto& controller : controllers_) {
        if (controller.config.controller_id == controller_id) return &controller;
    }
    return nullptr;
}

PiNode::ReplySlot* PiNode::find_slot(Controller& controller, std::uint64_t boot,
                                     std::uint64_t request_seq) {
    for (auto& slot : controller.replies) {
        if (slot.used && slot.boot_session == boot && slot.request_seq == request_seq) {
            return &slot;
        }
    }
    return nullptr;
}

std::size_t PiNode::open_replies() const {
    std::size_t count = 0;
    for (const auto& controller : controllers_) {
        for (const auto& slot : controller.replies) count += slot.used ? 1 : 0;
    }
    return count;
}

std::uint64_t PiNode::next_cue_id() {
    ++cue_seq_;
    return cue_id_base_ | (cue_seq_ & ((std::uint64_t{1} << kCueCounterBits) - 1));
}

bool PiNode::admit_unconfigured(const wire::Transaction& tx) {
    for (auto& fence : unconfigured_) {
        if (fence.controller_id == tx.controller_id && fence.session == tx.session_id) {
            if (tx.request_seq <= fence.highest_request_seq) return false;
            fence.highest_request_seq = tx.request_seq;
            return true;
        }
    }
    unconfigured_[unconfigured_next_] = {tx.controller_id, tx.session_id, tx.request_seq};
    unconfigured_next_ = (unconfigured_next_ + 1) % unconfigured_.size();
    return true;
}

PiNode::ReplyDetail PiNode::because(const char* reason) {
    ReplyDetail detail;
    detail.reason = reason;
    return detail;
}

void PiNode::on_controller_datagram(const std::uint8_t* data, std::size_t size,
                                    const sockaddr_in& from, std::uint64_t now) {
    ++counters_.controller_datagrams;
    wire::V03Envelope envelope;
    auto error = wire::decode_v03(data, size, envelope);
    if (error == wire::WireError::Ok && envelope.body != wire::V03Body::ControllerInput) {
        error = wire::WireError::UnexpectedBody;
    }
    if (error != wire::WireError::Ok) {
        // No transaction to address: counted, never answered.
        ++counters_.controller_decode_errors;
        ++counters_.wire_errors[static_cast<std::size_t>(error)];
        return;
    }
    const auto& in = envelope.controller_input;
    const auto& tx = in.transaction;
    const wire::Uuid* run_id = envelope.has_run_id ? &envelope.run_id : nullptr;
    if (tx.request_seq == 0) {
        // Sequences start at 1; 0 cannot be fenced, so it is never answered.
        ++counters_.controller_decode_errors;
        ++counters_.wire_errors[static_cast<std::size_t>(wire::WireError::MissingField)];
        return;
    }
    if (stopping_) {
        ++counters_.ignored_after_stop;
        return;
    }

    Controller* controller = find_controller(tx.controller_id);
    if (controller == nullptr) {
        // Answered once per transaction key, like a configured controller.
        if (!admit_unconfigured(tx)) {
            ++counters_.duplicate_inputs;
            return;
        }
        ++counters_.samples_answerable;
        ++counters_.unconfigured_controller;
        reply(from, tx, run_id, Outcome::InvalidInput, because("controller not configured"),
              in.sample_id, now, 0);
        return;
    }

    // Boot session handling: a new session restarts the controller. Samples of
    // a retired session are not answered: that controller has rebooted.
    if (!controller->has_session || controller->session != tx.session_id) {
        for (const auto& retired : controller->retired_sessions) {
            if (retired == tx.session_id) {
                ++counters_.stale_session_samples;
                return;
            }
        }
        const std::uint64_t boot = boot_id(tx.session_id);
        if (controller->has_session) {
            ++counters_.controller_restarts;
            controller->retired_sessions[controller->retired_next] = controller->session;
            controller->retired_next =
                (controller->retired_next + 1) % controller->retired_sessions.size();
            InputList done;
            router_.on_controller_restart(tx.controller_id, boot, now, &done);
            complete(done, Outcome::InternalError, "controller restarted");
            gestures_.on_controller_restart(tx.controller_id, boot);
        }
        controller->has_session = true;
        controller->session = tx.session_id;
        controller->boot_session = boot;
        controller->highest_request_seq = 0;
        controller->filter.reset();
        controller->serve.reset();
    }
    // Monotonic fence per boot session, before fusion: a repeated or older
    // transaction key (pending, answered, rejected or overflowed) is never
    // answered again, so exactly one reply exists per key.
    if (tx.request_seq <= controller->highest_request_seq) {
        ++counters_.duplicate_inputs;
        return;
    }
    controller->highest_request_seq = tx.request_seq;
    ++counters_.samples_answerable;
    controller->last_sample_pi_us = now;
    ++controller->samples_this_second;

    // Fusion. The controller clock orders the gyro integration.
    const std::uint64_t source_us =
        in.capture_timing_valid && in.capture_us != 0 ? in.capture_us : in.t0_us;
    controller->filter.update(in.specific_force_m_s2, in.angular_velocity_rad_s, source_us,
                              config_.fusion.gravity_gain);
    const bool raised = controller->serve.update(controller->filter, now, config_.fusion);
    const auto gesture =
        gestures_.observe(tx.controller_id, controller->boot_session, raised, now);

    RacketInput input;
    input.identity = {config_.run_id,
                      pi_session_id_,
                      tx.controller_id,
                      controller->boot_session,
                      tx.request_seq,
                      in.sample_id,
                      controller->config.player_slot,
                      config_.association_version,
                      config_.calibration_id};
    input.timing.imu_source_time_us = source_us;
    input.timing.capture_pi_us = now;
    input.pose.orientation_valid = controller->filter.valid();
    input.pose.orientation = controller->filter.orientation();
    input.motion.angular_velocity_rad_s =
        rotate(controller->filter.orientation(), in.angular_velocity_rad_s);
    const auto& grip = controller->grip;
    if (grip.valid && now >= grip.received_pi_us &&
        now - grip.received_pi_us <= config_.fusion.max_camera_age_us) {
        input.pose.position_valid = true;
        input.pose.grip_position_m = grip.position_m;
        input.timing.camera_frame_id = grip.frame_id;
        input.timing.camera_person_id = controller->config.person_id;
        ++counters_.inputs_with_position;
    }
    input.quality = in.sensor_saturated        ? InputQuality::SensorSaturated
                    : input.pose.position_valid ? InputQuality::Good
                                                : InputQuality::ImuOnly;
    if (gesture.code == GestureCode::Ok && gesture.observation.candidate) {
        input.serve = gesture.observation;
        ++counters_.serve_candidates;
    }
    input.timing.fusion_pi_us = now_us();

    const auto route = router_.on_input_sent(input, now);
    if (route != RouteCode::Accepted) {
        // Local rejection: never sent to Unity, answered once here.
        Outcome outcome = Outcome::InternalError;
        if (route == RouteCode::InvalidInput) outcome = Outcome::InvalidInput;
        if (route == RouteCode::PendingOverflow || route == RouteCode::ControllerCapacity) {
            outcome = Outcome::Overloaded;
        }
        if (route == RouteCode::ReplayedInput) outcome = Outcome::StaleInput;
        reply(from, tx, run_id, outcome, because("rejected by Pi"), in.sample_id, now, 0);
        return;
    }
    ReplySlot* slot = nullptr;
    for (auto& candidate : controller->replies) {
        if (!candidate.used && slot == nullptr) slot = &candidate;
    }
    if (slot == nullptr) {
        // Cannot happen: the router admits at most kPendingPerController.
        ++counters_.internal_errors;
        reply(from, tx, run_id, Outcome::InternalError, because("pi reply table full"),
              in.sample_id, now, 0);
        return;
    }
    *slot = ReplySlot{true,        tx.request_seq, controller->boot_session, tx.session_id,
                      run_id != nullptr, run_id != nullptr ? *run_id : wire::Uuid{}, from,
                      in.sample_id, now, 0};

    wire::V04Envelope out;
    out.sender_session_id = pi_session_id_;
    out.message_seq = ++unity_message_seq_;
    out.body = wire::V04Body::RacketInput;
    out.racket_input = input;
    wire::Buffer buffer;
    const auto length = wire::encode_v04(out, buffer);
    slot->unity_send_us = now_us();
    if (length == 0 ||
        ::sendto(unity_fd_, buffer.data(), length, 0,
                 reinterpret_cast<const sockaddr*>(&unity_addr_), sizeof(unity_addr_)) < 0) {
        // Stays pending and ends as a TIMEOUT reply, so it is still answered.
        ++counters_.unity_send_errors;
    }
}

void PiNode::on_camera_datagram(const std::uint8_t* data, std::size_t size, std::uint64_t now) {
    ++counters_.camera_datagrams;
    wire::V03Envelope envelope;
    auto error = wire::decode_v03(data, size, envelope);
    if (error == wire::WireError::Ok && envelope.body != wire::V03Body::SkeletonFrame &&
        envelope.body != wire::V03Body::FrameStatus) {
        error = wire::WireError::UnexpectedBody;
    }
    if (error != wire::WireError::Ok) {
        ++counters_.camera_decode_errors;
        ++counters_.wire_errors[static_cast<std::size_t>(error)];
        return;
    }
    last_camera_pi_us_ = now;
    if (envelope.body != wire::V03Body::SkeletonFrame) return;
    ++counters_.skeleton_frames;
    const auto& frame = envelope.skeleton_frame;
    for (auto& controller : controllers_) {
        if (controller.config.person_id == 0 || controller.config.person_id != frame.person_id) {
            continue;
        }
        // No camera clock map: the frame age is measured from Pi arrival.
        Grip grip;
        grip.valid = grip_from_skeleton(frame, controller.config.right_handed, config_.fusion,
                                        grip.position_m);
        grip.frame_id = frame.frame_id;
        grip.received_pi_us = now;
        controller.grip = grip;
        counters_.grip_frames_valid += grip.valid ? 1 : 0;
    }
}

void PiNode::on_unity_datagram(const std::uint8_t* data, std::size_t size, std::uint64_t now) {
    ++counters_.unity_datagrams;
    wire::V04Envelope envelope;
    auto error = wire::decode_v04(data, size, envelope);
    if (error == wire::WireError::Ok && envelope.body != wire::V04Body::InputResult) {
        error = wire::WireError::UnexpectedBody;
    }
    if (error != wire::WireError::Ok) {
        ++counters_.unity_decode_errors;
        ++counters_.wire_errors[static_cast<std::size_t>(error)];
        return;
    }
    const auto& result = envelope.input_result;
    const std::uint64_t session = result.unity_session_id;
    if (session == 0 || session != envelope.sender_session_id) {
        ++counters_.unity_session_mismatch;
        return;
    }
    if (session != router_.unity_session_id()) {
        bool retired = false;
        for (const auto old : retired_unity_sessions_) retired = retired || old == session;
        // Only a result for this Pi session that answers a pending input may
        // announce a new Unity session; anything else changes nothing.
        Controller* owner = find_controller(result.controller_id);
        const ReplySlot* match =
            owner == nullptr ? nullptr
                             : find_slot(*owner, result.controller_boot_session,
                                         result.request_sequence);
        const bool ours = result.run_id == config_.run_id &&
                          result.pi_session_id == pi_session_id_ && match != nullptr &&
                          match->sample_id == result.sample_id;
        if (!retired && !ours) {
            ++counters_.unity_session_unverified;
            return;
        }
        if (!retired) {
            // New Unity session: the first one, or a Unity restart.
            if (router_.unity_session_id() != 0) {
                ++counters_.unity_restarts;
                retired_unity_sessions_[retired_unity_next_] = router_.unity_session_id();
                retired_unity_next_ = (retired_unity_next_ + 1) % retired_unity_sessions_.size();
            }
            InputList done;
            router_.on_unity_session_restart(session, now, &done);
            complete(done, Outcome::InternalError, "unity restarted");
        }
    }

    const auto outcome = router_.on_result(result, now);
    const bool completed = outcome.code == RouteCode::Accepted ||
                           outcome.code == RouteCode::DuplicateContact ||
                           outcome.code == RouteCode::FeedbackExpired ||
                           outcome.code == RouteCode::TimedOut;
    if (!completed) return;  // Rejected (duplicate, late, unknown): no second reply.

    Controller* controller = find_controller(result.controller_id);
    ReplySlot* slot = controller == nullptr
                          ? nullptr
                          : find_slot(*controller, result.controller_boot_session,
                                      result.request_sequence);
    if (slot == nullptr) {
        ++counters_.internal_errors;
        return;
    }
    ReplyDetail detail;
    detail.unity_tick = result.unity_tick;
    detail.result_receive_us = now;
    Outcome reply_outcome = Outcome::Miss;
    if (outcome.code == RouteCode::TimedOut) {
        reply_outcome = Outcome::Timeout;
        detail.reason = "unity result after Pi timeout";
    } else {
        const bool eligible = outcome.feedback.has_value();
        switch (result.disposition) {
            case InputDisposition::AppliedNoContact: reply_outcome = Outcome::Miss; break;
            case InputDisposition::Hit:
                reply_outcome = Outcome::Hit;
                detail.has_cue = true;
                detail.contact_id = result.contact_id;  // Kept in the journal.
                detail.cue = {wire::CueKind::Hit, next_cue_id(), kHitIntensity, kHitDurationMs,
                              eligible};
                break;
            case InputDisposition::CompletedMiss:
                reply_outcome = Outcome::Miss;
                detail.has_cue = true;
                detail.cue = {wire::CueKind::Miss, next_cue_id(), kMissIntensity,
                              kMissDurationMs, eligible};
                break;
            case InputDisposition::InvalidInput:
                reply_outcome = Outcome::InvalidInput;
                detail.reason = "unity: invalid input";
                break;
            case InputDisposition::TechnicalFailure:
            case InputDisposition::Count:
                reply_outcome = Outcome::InternalError;
                detail.reason = "unity: technical failure";
                break;
        }
    }
    reply_slot(*controller, *slot, reply_outcome, detail);
}

void PiNode::complete(const InputList& done, Outcome outcome, const char* reason) {
    for (const auto& id : done) {
        Controller* controller = find_controller(id.controller_id);
        ReplySlot* slot = controller == nullptr
                              ? nullptr
                              : find_slot(*controller, id.controller_boot_session,
                                          id.request_sequence);
        if (slot == nullptr) {
            ++counters_.internal_errors;
            continue;
        }
        reply_slot(*controller, *slot, outcome, because(reason));
    }
}

void PiNode::reply_slot(Controller& controller, ReplySlot& slot, Outcome outcome,
                        const ReplyDetail& detail) {
    const wire::Transaction tx{controller.config.controller_id, slot.session, slot.request_seq};
    reply(slot.from, tx, slot.has_run_id ? &slot.run_id : nullptr, outcome, detail,
          slot.sample_id, slot.pi_receive_us, slot.unity_send_us);
    slot.used = false;
}

void PiNode::reply(const sockaddr_in& to, const wire::Transaction& tx, const wire::Uuid* run_id,
                   Outcome outcome, const ReplyDetail& detail, std::uint64_t sample_id,
                   std::uint64_t pi_receive_us, std::uint64_t unity_send_us) {
    wire::V03Envelope envelope;
    envelope.major = 0;
    envelope.minor = 3;
    envelope.sender_id = config_.feedback_sender_id;
    envelope.has_sender_session = true;
    envelope.sender_session_id = pi_session_bytes_;
    envelope.message_seq = ++feedback_message_seq_;
    envelope.clock_id = kFeedbackClockId;
    if (run_id != nullptr) {
        envelope.has_run_id = true;
        envelope.run_id = *run_id;
    }
    envelope.body = wire::V03Body::FeedbackResult;
    auto& fb = envelope.feedback_result;
    fb.transaction = tx;
    fb.outcome = outcome;
    // The controller requires committed exactly for HIT and MISS.
    fb.committed = outcome == Outcome::Hit || outcome == Outcome::Miss;
    fb.simulation_tick = detail.unity_tick;
    fb.has_cue = detail.has_cue;
    fb.cue = detail.cue;
    fb.reason = detail.reason;

    // Recheck the Pi cue cutoff right before sending (best effort, Pi clock).
    const std::uint64_t send_us = now_us();
    if (fb.cue.electrical_eligible &&
        send_us >= pi_receive_us + config_.router.feedback_expiry_us) {
        fb.cue.electrical_eligible = false;
        ++counters_.late_cues_suppressed;
    }
    envelope.sent_time_us = send_us;
    wire::Buffer buffer;
    const auto length = wire::encode_v03(envelope, buffer);
    if (length == 0 || ::sendto(controller_fd_, buffer.data(), length, 0,
                                reinterpret_cast<const sockaddr*>(&to), sizeof(to)) < 0) {
        ++counters_.reply_send_errors;
    } else {
        ++counters_.replies_sent;
        ++counters_.replies[static_cast<std::size_t>(outcome)];
        if (fb.has_cue && fb.cue.electrical_eligible) {
            counters_.cues_hit += fb.cue.kind == wire::CueKind::Hit ? 1 : 0;
            counters_.cues_miss += fb.cue.kind == wire::CueKind::Miss ? 1 : 0;
        }
    }
    journal_row(tx.controller_id, tx.request_seq, sample_id, pi_receive_us, unity_send_us,
                detail.result_receive_us, send_us, outcome, fb.has_cue ? &fb.cue : nullptr,
                detail.contact_id, detail.reason);
}

void PiNode::run_timers(std::uint64_t now) {
    InputList done;
    router_.poll_timeouts(now, &done);
    complete(done, Outcome::Timeout, "no unity result before Pi timeout");
    if (now >= next_status_us_) {
        send_status(now);
        next_status_us_ = now + config_.status_period_us;
    }
    if (now >= next_rate_us_) {
        for (auto& controller : controllers_) {
            controller.samples_per_s = static_cast<float>(controller.samples_this_second);
            controller.samples_this_second = 0;
        }
        next_rate_us_ = now + 1000000;
    }
    if (journal_ != nullptr && now >= next_journal_flush_us_) {
        flush_journal();
        next_journal_flush_us_ = now + config_.journal_flush_us;
    }
}

void PiNode::send_status(std::uint64_t now) {
    wire::V04Envelope envelope;
    envelope.sender_session_id = pi_session_id_;
    envelope.message_seq = ++unity_message_seq_;
    envelope.body = wire::V04Body::PiStatus;
    auto& s = envelope.pi_status;
    s.pi_session_id = pi_session_id_;
    s.pi_time_us = now;
    const auto age_ms = [now](std::uint64_t then) {
        return then == 0 ? 0u : static_cast<std::uint32_t>((now - then) / 1000u);
    };
    s.camera_connected =
        last_camera_pi_us_ != 0 && now - last_camera_pi_us_ <= config_.connected_window_us;
    s.camera_last_frame_age_ms = age_ms(last_camera_pi_us_);
    for (const auto& controller : controllers_) {
        wire::ControllerStatus c;
        c.controller_id = controller.config.controller_id;
        c.player_slot = controller.config.player_slot;
        c.connected = controller.last_sample_pi_us != 0 &&
                      now - controller.last_sample_pi_us <= config_.connected_window_us;
        c.last_sample_age_ms = age_ms(controller.last_sample_pi_us);
        c.samples_per_s = controller.samples_per_s;
        s.controllers.push_back(c);
    }
    const auto& r = router_.counters();
    s.inputs_sent = r.inputs_sent;
    s.results_accepted = r.results_accepted;
    s.timeouts = r.timeouts;
    s.feedback_routed = r.feedback_routed;
    s.inputs_rejected = r.inputs_rejected;
    s.results_rejected = r.results_rejected;
    s.replies_sent = counters_.replies_sent;
    wire::Buffer buffer;
    const auto length = wire::encode_v04(envelope, buffer);
    if (length != 0 &&
        ::sendto(unity_fd_, buffer.data(), length, 0,
                 reinterpret_cast<const sockaddr*>(&unity_addr_), sizeof(unity_addr_)) >= 0) {
        ++counters_.status_sent;
    } else {
        ++counters_.unity_send_errors;
    }
}

void PiNode::journal_row(std::uint32_t controller_id, std::uint64_t request_seq,
                         std::uint64_t sample_id, std::uint64_t pi_receive_us,
                         std::uint64_t unity_send_us, std::uint64_t result_receive_us,
                         std::uint64_t reply_send_us, Outcome outcome, const wire::Cue* cue,
                         std::uint64_t contact_id, const char* reason) {
    if (journal_ == nullptr) return;
    char row[256];
    const int n = std::snprintf(
        row, sizeof(row),
        "%" PRIu32 ",%" PRIu64 ",%" PRIu64 ",%" PRIu64 ",%" PRIu64 ",%" PRIu64 ",%" PRIu64
        ",%s,%s,%" PRIu64 ",%d,%" PRIu64 ",%s\n",
        controller_id, request_seq, sample_id, pi_receive_us, unity_send_us, result_receive_us,
        reply_send_us, outcome_name(outcome), cue != nullptr ? cue_name(cue->kind) : "NONE",
        cue != nullptr ? cue->cue_id : 0, cue != nullptr && cue->electrical_eligible ? 1 : 0,
        contact_id, reason != nullptr ? reason : "");
    if (n <= 0 || journal_buffer_.size() + static_cast<std::size_t>(n) > kMaxJournalBuffer) {
        ++counters_.journal_rows_lost;
        return;
    }
    journal_buffer_.append(row, std::min(static_cast<std::size_t>(n), sizeof(row) - 1));
}

void PiNode::flush_journal() {
    if (journal_ == nullptr || journal_buffer_.empty()) return;
    // Test-only simplification: a blocking write in the loop, at most every 100 ms.
    std::fwrite(journal_buffer_.data(), 1, journal_buffer_.size(), journal_);
    std::fflush(journal_);
    journal_buffer_.clear();
}

void PiNode::stop() {
    if (!stopping_) {
        stopping_ = true;
        // Answer every open sample once, without a cue, before closing.
        for (auto& controller : controllers_) {
            for (auto& slot : controller.replies) {
                if (slot.used) {
                    reply_slot(controller, slot, Outcome::Timeout, because("pi node stopping"));
                }
            }
        }
    }
    flush_journal();
}

void PiNode::finish() { flush_journal(); }

std::string PiNode::summary() const {
    const auto& c = counters_;
    const auto& r = router_.counters();
    char text[640];
    std::snprintf(
        text, sizeof(text),
        "rx ctrl=%" PRIu64 " cam=%" PRIu64 " unity=%" PRIu64 " | inputs sent=%" PRIu64
        " rejected=%" PRIu64 " | results ok=%" PRIu64 " rejected=%" PRIu64 " timeouts=%" PRIu64
        " retired=%" PRIu64 " | replies=%" PRIu64 " (hit=%" PRIu64 " miss=%" PRIu64
        " timeout=%" PRIu64 " other=%" PRIu64 ") open=%zu | cues hit=%" PRIu64 " miss=%" PRIu64
        " dup=%" PRIu64 " | pos=%" PRIu64 " serve=%" PRIu64
        " | errors decode=%" PRIu64 "/%" PRIu64 "/%" PRIu64
        " send=%" PRIu64 "/%" PRIu64 " internal=%" PRIu64 " | unity restarts=%" PRIu64,
        c.controller_datagrams, c.camera_datagrams, c.unity_datagrams, r.inputs_sent,
        r.inputs_rejected, r.results_accepted, r.results_rejected, r.timeouts, r.retired,
        c.replies_sent, c.replies[static_cast<std::size_t>(Outcome::Hit)],
        c.replies[static_cast<std::size_t>(Outcome::Miss)],
        c.replies[static_cast<std::size_t>(Outcome::Timeout)],
        c.replies_sent - c.replies[static_cast<std::size_t>(Outcome::Hit)] -
            c.replies[static_cast<std::size_t>(Outcome::Miss)] -
            c.replies[static_cast<std::size_t>(Outcome::Timeout)],
        open_replies(), c.cues_hit, c.cues_miss, c.duplicate_inputs, c.inputs_with_position,
        c.serve_candidates,
        c.controller_decode_errors, c.camera_decode_errors, c.unity_decode_errors,
        c.unity_send_errors, c.reply_send_errors, c.internal_errors, c.unity_restarts);
    return text;
}

}  // namespace motion_tennis::physics::successor
