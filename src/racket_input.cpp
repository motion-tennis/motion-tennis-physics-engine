#include "motion_tennis/physics/racket_input.hpp"

#include <cmath>

namespace motion_tennis::physics::successor {
namespace {

bool finite(const Vec3& v) {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

std::size_t index(RouteCode code) { return static_cast<std::size_t>(code); }

bool well_formed(const InputResult& result) {
    if (result.disposition >= InputDisposition::Count || result.serve >= ServeDisposition::Count) {
        return false;
    }
    const bool hit = result.disposition == InputDisposition::Hit;
    const bool cue_kind = hit || result.disposition == InputDisposition::CompletedMiss;
    // No hit without a contact identity, and no fabricated contact fields.
    if (hit != (result.contact_id != 0) || hit != (result.contact_tick != 0)) return false;
    if (result.feedback_eligible && !cue_kind) return false;
    return result.gesture_id != 0 || result.serve == ServeDisposition::NotSupplied;
}

}  // namespace

InputCheck validate(const RacketInput& input) {
    const auto& id = input.identity;
    if (id.run_id == 0 || id.pi_session_id == 0 || id.controller_id == 0 ||
        id.controller_boot_session == 0 || id.request_sequence == 0 || id.sample_id == 0 ||
        id.association_version == 0) {
        return InputCheck::MissingIdentity;
    }
    if (id.player_slot < kMinPlayerSlot || id.player_slot > kMaxPlayerSlot) {
        return InputCheck::SlotOutOfRange;
    }
    if (id.calibration_id == 0) return InputCheck::MissingCalibration;

    // An invalid position or orientation is still sent, but as finite values.
    const auto& q = input.pose.orientation;
    if (!finite(input.pose.grip_position_m) || !std::isfinite(q.x) || !std::isfinite(q.y) ||
        !std::isfinite(q.z) || !std::isfinite(q.w) ||
        !finite(input.motion.angular_velocity_rad_s) ||
        (input.motion.linear_velocity_valid && !finite(input.motion.linear_velocity_m_s))) {
        return InputCheck::NonFiniteValue;
    }
    const double norm_sq = double{q.x} * q.x + double{q.y} * q.y + double{q.z} * q.z +
                           double{q.w} * q.w;
    if (std::fabs(norm_sq - 1.0) > kQuaternionNormTolerance) {
        return InputCheck::NonNormalizedQuaternion;
    }

    const auto& t = input.timing;
    if (t.capture_pi_us == 0 || t.fusion_pi_us < t.capture_pi_us) {
        return InputCheck::InvalidTiming;
    }
    if (input.quality == InputQuality::Unspecified) return InputCheck::QualityUnspecified;

    const auto& serve = input.serve;
    const bool none_ok = !serve.candidate && serve.gesture_id == 0;
    const bool candidate_ok = serve.candidate && serve.gesture_id != 0 &&
                              serve.onset_pi_us != 0 && serve.onset_pi_us <= t.fusion_pi_us;
    if (!none_ok && !candidate_ok) return InputCheck::InvalidServeObservation;
    return InputCheck::Ok;
}

GestureResult ServeGestureTracker::reject(GestureCode code) {
    ++rejections_[static_cast<std::size_t>(code)];
    return {code, {}};
}

GestureResult ServeGestureTracker::observe(std::uint32_t controller_id,
                                           std::uint64_t boot_session, bool detector_candidate,
                                           std::uint64_t now_pi_us) {
    Slot* slot = nullptr;
    for (auto& candidate : slots_) {
        if (candidate.used && candidate.controller_id == controller_id) slot = &candidate;
    }
    if (slot == nullptr) {
        for (auto& candidate : slots_) {
            if (!candidate.used && slot == nullptr) slot = &candidate;
        }
        if (slot == nullptr) return reject(GestureCode::ControllerCapacity);
        *slot = Slot{};
        slot->used = true;
        slot->controller_id = controller_id;
        slot->boot_session = boot_session;
    }
    // A delayed sample from another boot session must not disturb the gesture.
    if (slot->boot_session != boot_session) return reject(GestureCode::BootSessionMismatch);

    if (!detector_candidate) {
        slot->active = false;  // Candidate ended: the next candidate rearms.
        return {};
    }
    if (!slot->active) {
        if (next_gesture_id_ == 0) return reject(GestureCode::IdsExhausted);
        slot->active = true;
        slot->gesture_id = next_gesture_id_++;  // Wraps to 0 = exhausted.
        slot->onset_pi_us = now_pi_us;
    }
    return {GestureCode::Ok, ServeObservation{true, slot->gesture_id, slot->onset_pi_us}};
}

void ServeGestureTracker::on_controller_restart(std::uint32_t controller_id,
                                                std::uint64_t boot_session) {
    for (auto& slot : slots_) {
        if (!slot.used || slot.controller_id != controller_id) continue;
        slot.boot_session = boot_session;
        slot.active = false;  // Gesture IDs are never reused within the Pi session.
    }
}

void ServeGestureTracker::reset() {
    slots_ = {};
    next_gesture_id_ = 1;
}

void TraceRing::push(const TraceRecord& record) {
    if (size_ == kTraceCapacity) {
        head_ = (head_ + 1) % kTraceCapacity;  // Overwrite the oldest record.
        --size_;
        ++records_lost_;
    }
    items_[(head_ + size_) % kTraceCapacity] = record;
    ++size_;
}

BoundedVector<TraceRecord, kTraceCapacity> TraceRing::take() {
    BoundedVector<TraceRecord, kTraceCapacity> out;
    for (std::size_t i = 0; i < size_; ++i) out.push_back(items_[(head_ + i) % kTraceCapacity]);
    head_ = 0;
    size_ = 0;
    return out;
}

ResultRouter::Controller* ResultRouter::find(std::uint32_t controller_id) {
    for (auto& controller : controllers_) {
        if (controller.used && controller.controller_id == controller_id) return &controller;
    }
    return nullptr;
}

void ResultRouter::record(TraceKind kind, RouteCode route, const Pending& pending,
                          std::uint64_t contact_id, std::uint64_t now, InputCheck check) {
    const auto& id = pending.identity;
    TraceRecord record;
    record.kind = kind;
    record.route = route;
    record.input_check = check;
    record.run_id = id.run_id;
    record.pi_session_id = id.pi_session_id;
    record.unity_session_id = unity_session_id_;
    record.controller_id = id.controller_id;
    record.controller_boot_session = id.controller_boot_session;
    record.request_sequence = id.request_sequence;
    record.sample_id = id.sample_id;
    record.gesture_id = pending.gesture_id;
    record.contact_id = contact_id;
    record.pi_us = now;
    trace_.push(record);
}

RouteCode ResultRouter::on_input_sent(const RacketInput& input, std::uint64_t t0_pi_us) {
    const auto& id = input.identity;
    const Pending entry{true, id, input.serve.gesture_id, t0_pi_us};
    const auto reject = [&](RouteCode code, InputCheck check = InputCheck::Ok) {
        ++counters_.inputs_rejected;
        ++counters_.by_code[index(code)];
        record(TraceKind::InputRejected, code, entry, 0, t0_pi_us, check);
        return code;
    };

    const auto check = validate(input);
    if (check != InputCheck::Ok) return reject(RouteCode::InvalidInput, check);
    if (id.run_id != run_id_ || id.pi_session_id != pi_session_id_) {
        return reject(RouteCode::WrongPiSession);
    }
    Controller* controller = find(id.controller_id);
    if (controller == nullptr) {
        for (auto& free_slot : controllers_) {
            if (!free_slot.used && controller == nullptr) controller = &free_slot;
        }
        if (controller == nullptr) return reject(RouteCode::ControllerCapacity);
        *controller = Controller{};
        controller->used = true;
        controller->controller_id = id.controller_id;
        controller->boot_session = id.controller_boot_session;
        controller->player_slot = id.player_slot;
        controller->association_version = id.association_version;
    }
    // New boot sessions and associations must be announced explicitly.
    if (controller->boot_session != id.controller_boot_session) {
        return reject(RouteCode::BootSessionMismatch);
    }
    if (controller->player_slot != id.player_slot ||
        controller->association_version != id.association_version) {
        return reject(RouteCode::AssociationMismatch);
    }
    // Monotonic fence: also rejects a reused transaction key with a new sample.
    if (id.request_sequence <= controller->highest_request_sequence) {
        return reject(RouteCode::ReplayedInput);
    }
    Pending* slot = nullptr;
    for (auto& pending : controller->pending) {
        if (!pending.used && slot == nullptr) slot = &pending;
    }
    if (slot == nullptr) return reject(RouteCode::PendingOverflow);

    controller->highest_request_sequence = id.request_sequence;
    *slot = entry;
    ++counters_.inputs_sent;
    record(TraceKind::InputSent, RouteCode::Accepted, *slot, 0, t0_pi_us);
    return RouteCode::Accepted;
}

ResultOutcome ResultRouter::reject_result(RouteCode code, const InputResult& result,
                                          std::uint64_t now) {
    ++counters_.results_rejected;
    ++counters_.by_code[index(code)];
    TraceRecord record;
    record.kind = TraceKind::ResultRejected;
    record.route = code;
    record.run_id = result.run_id;
    record.pi_session_id = result.pi_session_id;
    record.unity_session_id = result.unity_session_id;
    record.controller_id = result.controller_id;
    record.controller_boot_session = result.controller_boot_session;
    record.request_sequence = result.request_sequence;
    record.sample_id = result.sample_id;
    record.gesture_id = result.gesture_id;
    record.contact_id = result.contact_id;
    record.pi_us = now;
    trace_.push(record);
    return {code, std::nullopt};
}

ResultOutcome ResultRouter::on_result(const InputResult& result, std::uint64_t now_pi_us) {
    if (result.run_id != run_id_ || result.pi_session_id != pi_session_id_) {
        return reject_result(RouteCode::WrongPiSession, result, now_pi_us);
    }
    if (unity_session_id_ == 0) return reject_result(RouteCode::NoUnitySession, result, now_pi_us);
    if (result.unity_session_id != unity_session_id_) {
        return reject_result(RouteCode::OldUnitySession, result, now_pi_us);
    }
    if (!well_formed(result)) return reject_result(RouteCode::InvalidResult, result, now_pi_us);
    Controller* controller = find(result.controller_id);
    if (controller == nullptr) {
        return reject_result(RouteCode::UnknownController, result, now_pi_us);
    }
    if (result.controller_boot_session != controller->boot_session) {
        return reject_result(RouteCode::OldBootSession, result, now_pi_us);
    }
    Pending* pending = nullptr;
    for (auto& candidate : controller->pending) {
        if (candidate.used && candidate.identity.request_sequence == result.request_sequence) {
            pending = &candidate;
        }
    }
    if (pending == nullptr) {
        // Duplicate, timed out, retired or never sent: never a cue.
        const bool seen = result.request_sequence <= controller->highest_request_sequence;
        return reject_result(seen ? RouteCode::ResultNotPending : RouteCode::UnknownInput, result,
                             now_pi_us);
    }
    const auto& id = pending->identity;
    if (id.sample_id != result.sample_id || id.player_slot != result.player_slot ||
        id.association_version != result.association_version ||
        pending->gesture_id != result.gesture_id) {
        return reject_result(RouteCode::IdentityMismatch, result, now_pi_us);
    }
    if (now_pi_us < pending->t0_pi_us) {
        return reject_result(RouteCode::InvalidResult, result, now_pi_us);
    }

    const Pending done = *pending;
    pending->used = false;
    if (now_pi_us - done.t0_pi_us >= config_.result_timeout_us) {
        // Same accounting as poll_timeouts: the input is a timeout failure.
        ++counters_.timeouts;
        ++counters_.results_rejected;
        ++counters_.by_code[index(RouteCode::TimedOut)];
        record(TraceKind::Timeout, RouteCode::TimedOut, done, result.contact_id, now_pi_us);
        return {RouteCode::TimedOut, std::nullopt};
    }

    ++counters_.results_accepted;
    RouteCode code = RouteCode::Accepted;
    std::optional<CueKind> cue;
    switch (result.disposition) {
        case InputDisposition::AppliedNoContact: ++counters_.applied_no_contact; break;
        case InputDisposition::InvalidInput: ++counters_.unity_invalid_inputs; break;
        case InputDisposition::TechnicalFailure: ++counters_.unity_technical_failures; break;
        case InputDisposition::CompletedMiss:
            ++counters_.completed_misses;
            cue = CueKind::CompletedMiss;
            break;
        case InputDisposition::Hit:
            if (result.contact_id <= highest_contact_id_) {
                ++counters_.duplicate_contacts;
                code = RouteCode::DuplicateContact;
                break;
            }
            // A Unity contact stays a game event even if its cue is late.
            highest_contact_id_ = result.contact_id;
            ++counters_.hits_recorded;
            cue = CueKind::Hit;
            break;
        case InputDisposition::Count: break;  // Excluded by well_formed().
    }
    ++counters_.by_code[index(code)];
    record(TraceKind::ResultAccepted, code, done, result.contact_id, now_pi_us);
    if (!cue || !result.feedback_eligible) return {code, std::nullopt};

    const std::uint64_t deadline = done.t0_pi_us + config_.feedback_expiry_us;
    if (now_pi_us >= deadline) {
        ++counters_.late_no_feedback;
        ++counters_.by_code[index(RouteCode::FeedbackExpired)];
        record(TraceKind::LateNoFeedback, RouteCode::FeedbackExpired, done, result.contact_id,
               now_pi_us);
        return {RouteCode::FeedbackExpired, std::nullopt};
    }
    ++counters_.feedback_routed;
    record(TraceKind::FeedbackRouted, RouteCode::Accepted, done, result.contact_id, now_pi_us);
    return {RouteCode::Accepted,
            FeedbackCommand{id.controller_id, id.controller_boot_session, id.request_sequence,
                            id.sample_id, result.contact_id, *cue, deadline}};
}

std::size_t ResultRouter::poll_timeouts(std::uint64_t now_pi_us, InputList* done) {
    std::size_t expired = 0;
    for (auto& controller : controllers_) {
        for (auto& pending : controller.pending) {
            if (!pending.used || now_pi_us < pending.t0_pi_us ||
                now_pi_us - pending.t0_pi_us < config_.result_timeout_us) {
                continue;
            }
            pending.used = false;
            ++counters_.timeouts;
            ++counters_.by_code[index(RouteCode::TimedOut)];
            ++expired;
            record(TraceKind::Timeout, RouteCode::TimedOut, pending, 0, now_pi_us);
            if (done != nullptr) done->push_back(pending.identity);
        }
    }
    return expired;
}

void ResultRouter::retire(Controller& controller, RouteCode reason, std::uint64_t now,
                          InputList* done) {
    for (auto& pending : controller.pending) {
        if (!pending.used) continue;
        pending.used = false;
        ++counters_.retired;
        ++counters_.by_code[index(reason)];
        record(TraceKind::Retired, reason, pending, 0, now);
        if (done != nullptr) done->push_back(pending.identity);
    }
}

void ResultRouter::on_unity_session_restart(std::uint64_t unity_session_id,
                                            std::uint64_t now_pi_us, InputList* done) {
    if (unity_session_id == unity_session_id_) return;  // Idempotent repeat.
    if (unity_session_id_ != 0) {
        for (auto& controller : controllers_) {
            retire(controller, RouteCode::RetiredUnityRestart, now_pi_us, done);
        }
    }
    unity_session_id_ = unity_session_id;
    highest_contact_id_ = 0;  // Old-session contacts are fenced by the session check.
}

void ResultRouter::on_controller_restart(std::uint32_t controller_id, std::uint64_t boot_session,
                                         std::uint64_t now_pi_us, InputList* done) {
    Controller* controller = find(controller_id);
    if (controller == nullptr || controller->boot_session == boot_session) return;
    retire(*controller, RouteCode::RetiredControllerRestart, now_pi_us, done);
    controller->boot_session = boot_session;
    controller->highest_request_sequence = 0;  // Sequences restart with the boot session.
}

void ResultRouter::on_association_change(std::uint32_t controller_id, std::uint32_t player_slot,
                                         std::uint32_t association_version,
                                         std::uint64_t now_pi_us, InputList* done) {
    Controller* controller = find(controller_id);
    if (controller == nullptr || (controller->player_slot == player_slot &&
                                  controller->association_version == association_version)) {
        return;
    }
    retire(*controller, RouteCode::RetiredAssociationChange, now_pi_us, done);
    controller->player_slot = player_slot;
    controller->association_version = association_version;
}

std::size_t ResultRouter::pending() const {
    std::size_t count = 0;
    for (const auto& controller : controllers_) {
        for (const auto& pending : controller.pending) count += pending.used ? 1 : 0;
    }
    return count;
}

}  // namespace motion_tennis::physics::successor
