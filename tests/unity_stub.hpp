#pragma once

// Deterministic fake Unity for offline router tests. It is not a ball
// simulation: hits come from a fixed script keyed by sample ID, and serve
// dispositions follow the proposed successor rules (ADR 0014) literally.
#include <cstdint>

#include "motion_tennis/physics/bounded_vector.hpp"
#include "motion_tennis/physics/racket_input.hpp"

namespace motion_tennis::physics::successor::testing {

enum class GamePhase : std::uint32_t { Serve, Rally };
enum class Delivery : std::uint32_t { Normal, Drop, Duplicate, WrongSession };

struct ScriptedHit {
    std::uint64_t sample_id = 0;
    std::uint64_t contact_id = 0;
};

struct ScriptedMiss {
    std::uint64_t sample_id = 0;
};

class UnityStub {
public:
    std::uint64_t session_id = 1;
    std::uint64_t tick = 100;
    GamePhase phase = GamePhase::Rally;
    std::uint32_t server_slot = 1;
    BoundedVector<ScriptedHit, 8> hits;
    BoundedVector<ScriptedMiss, 8> misses;

    // Returns zero (Drop), one or two (Duplicate) results; delay is modelled by
    // the caller choosing the Pi time at which each result is delivered.
    BoundedVector<InputResult, 2> process(const RacketInput& input,
                                          Delivery delivery = Delivery::Normal) {
        BoundedVector<InputResult, 2> out;
        const auto result = decide(input);
        if (delivery == Delivery::Drop) return out;
        out.push_back(result);
        if (delivery == Delivery::Duplicate) out.push_back(result);
        if (delivery == Delivery::WrongSession) out[0].unity_session_id = session_id + 1000;
        return out;
    }

private:
    InputResult decide(const RacketInput& input) {
        ++tick;
        const auto& id = input.identity;
        InputResult result;
        result.run_id = id.run_id;
        result.pi_session_id = id.pi_session_id;
        result.player_slot = id.player_slot;
        result.association_version = id.association_version;
        result.controller_id = id.controller_id;
        result.controller_boot_session = id.controller_boot_session;
        result.request_sequence = id.request_sequence;
        result.sample_id = id.sample_id;
        result.gesture_id = input.serve.gesture_id;
        result.unity_session_id = session_id;
        result.unity_tick = tick;
        if (validate(input) != InputCheck::Ok) {
            result.disposition = InputDisposition::InvalidInput;
            return result;
        }
        result.serve = serve_disposition(input);
        result.disposition = InputDisposition::AppliedNoContact;
        for (const auto& hit : hits) {
            if (hit.sample_id != id.sample_id) continue;
            result.disposition = InputDisposition::Hit;
            result.contact_id = hit.contact_id;
            result.contact_tick = tick;
            result.feedback_eligible = true;
        }
        for (const auto& miss : misses) {
            if (miss.sample_id != id.sample_id) continue;
            result.disposition = InputDisposition::CompletedMiss;
            result.feedback_eligible = true;
        }
        return result;
    }

    ServeDisposition serve_disposition(const RacketInput& input) {
        if (!input.serve.candidate) return ServeDisposition::NotSupplied;
        if (phase != GamePhase::Serve) return ServeDisposition::IrrelevantPhase;
        if (input.identity.player_slot != server_slot) return ServeDisposition::WrongServer;
        for (const auto used : used_gestures_) {
            if (used == input.serve.gesture_id) return ServeDisposition::Duplicate;
        }
        used_gestures_.push_back(input.serve.gesture_id);
        return ServeDisposition::Used;
    }

    BoundedVector<std::uint32_t, 16> used_gestures_;
};

}  // namespace motion_tennis::physics::successor::testing
