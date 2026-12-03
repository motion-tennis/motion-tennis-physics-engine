// Offline checks for the proposed ADR 0014 Pi racket-input path. Inputs, gesture
// detector booleans and Unity results are synthetic fixtures; fusion, the wire
// codec and transport are covered by wire_codec_tests and pi_node_tests.
#include <cstdio>
#include <limits>

#include "motion_tennis/physics/racket_input.hpp"
#include "unity_stub.hpp"

using namespace motion_tennis::physics::successor;
using namespace motion_tennis::physics::successor::testing;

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

constexpr std::uint64_t kT0 = 1000000;

RacketInput make_input(std::uint64_t sample, std::uint32_t controller = 11,
                       std::uint32_t slot = 1, std::uint64_t boot = 7) {
    RacketInput input;
    input.identity = {501, 601, controller, boot, sample, sample, slot, 1, 9001};
    input.timing = {sample * 5000, kT0 - 4000, kT0 - 1000, 40 + sample, 3};
    input.pose = {{0.2f, 0.1f, 0.3f}, true, false, {0.0f, 0.0f, 0.0f, 1.0f}, true};
    input.motion = {{0.0f, 3.0f, 0.0f}, {1.0f, 0.0f, -2.0f}, true};
    input.quality = InputQuality::Good;
    return input;
}

ResultRouter started_router(RouterConfig config = {}) {
    ResultRouter router(501, 601, config);
    router.on_unity_session_restart(1, 0);
    return router;
}

// Unity's answer to input, rewritten as an eligible hit with contact_id.
InputResult hit_result(UnityStub& unity, const RacketInput& input, std::uint64_t contact_id) {
    auto result = unity.process(input)[0];
    result.disposition = InputDisposition::Hit;
    result.contact_id = contact_id;
    result.contact_tick = result.unity_tick;
    result.feedback_eligible = true;
    return result;
}

RacketInput next_input(RacketInput input, std::uint64_t sequence) {
    input.identity.request_sequence = sequence;
    input.identity.sample_id = sequence;
    return input;
}

bool accounted(const ResultRouter& router) {
    const auto& c = router.counters();
    return c.inputs_sent == c.results_accepted + c.timeouts + c.retired + router.pending();
}
}  // namespace

int main() {
    test("validate rejects invalid input so it never reaches hit feedback (F-06, F-11)", [] {
        CHECK(validate(make_input(1)) == InputCheck::Ok);
        auto input = make_input(1);
        input.identity.controller_id = 0;
        CHECK(validate(input) == InputCheck::MissingIdentity);
        input = make_input(1);
        input.identity.request_sequence = 0;
        CHECK(validate(input) == InputCheck::MissingIdentity);
        input = make_input(1, 11, 5);
        CHECK(validate(input) == InputCheck::SlotOutOfRange);
        input = make_input(1);
        input.identity.calibration_id = 0;
        CHECK(validate(input) == InputCheck::MissingCalibration);
        input = make_input(1);
        input.pose.position_valid = false;  // Camera-less sample stays valid.
        input.quality = InputQuality::ImuOnly;
        CHECK(validate(input) == InputCheck::Ok);
        input = make_input(1);
        input.pose.grip_position_m.x = std::numeric_limits<float>::quiet_NaN();
        CHECK(validate(input) == InputCheck::NonFiniteValue);
        input = make_input(1);
        input.pose.orientation = {0.0f, 0.0f, 0.0f, 1.2f};
        CHECK(validate(input) == InputCheck::NonNormalizedQuaternion);
        input = make_input(1);
        input.timing.fusion_pi_us = input.timing.capture_pi_us - 1;
        CHECK(validate(input) == InputCheck::InvalidTiming);
        input = make_input(1);
        input.quality = InputQuality::Unspecified;
        CHECK(validate(input) == InputCheck::QualityUnspecified);
        input = make_input(1);
        input.serve = {true, 0, kT0 - 2000};
        CHECK(validate(input) == InputCheck::InvalidServeObservation);

        auto router = started_router();
        input = make_input(1);
        input.quality = InputQuality::Unspecified;
        CHECK(router.on_input_sent(input, kT0) == RouteCode::InvalidInput);
        UnityStub unity;
        unity.hits.push_back({1, 77});
        const auto results = unity.process(input);
        CHECK(results[0].disposition == InputDisposition::InvalidInput);
        const auto outcome = router.on_result(results[0], kT0 + 1000);
        CHECK(outcome.code == RouteCode::UnknownController && !outcome.feedback);
        CHECK(router.counters().inputs_rejected == 1 && router.counters().hits_recorded == 0);
        const auto records = router.trace().take();
        CHECK(records.size() == 2 && records[0].kind == TraceKind::InputRejected);
        CHECK(records[0].route == RouteCode::InvalidInput);
        CHECK(records[0].input_check == InputCheck::QualityUnspecified);
    });

    test("serve gesture ID stays stable while held and changes after rearm (F-17)", [] {
        ServeGestureTracker tracker;
        const auto first = tracker.observe(11, 7, true, 100).observation;
        const auto held = tracker.observe(11, 7, true, 105).observation;
        CHECK(first.candidate && first.gesture_id != 0);
        CHECK(first.gesture_id == held.gesture_id && held.onset_pi_us == 100);
        const auto ended = tracker.observe(11, 7, false, 110);
        CHECK(ended.code == GestureCode::Ok && !ended.observation.candidate);
        CHECK(ended.observation.gesture_id == 0);
        const auto rearmed = tracker.observe(11, 7, true, 115).observation;
        CHECK(rearmed.gesture_id != 0 && rearmed.gesture_id != first.gesture_id);
        const auto other = tracker.observe(12, 3, true, 115).observation;
        CHECK(other.gesture_id != 0 && other.gesture_id != rearmed.gesture_id);
    });

    test("gesture state never moves backward across boot sessions (F-17, F-20)", [] {
        ServeGestureTracker tracker;
        const auto held = tracker.observe(11, 7, true, 100).observation;
        // Samples from another boot session neither end nor restart the gesture.
        CHECK(tracker.observe(11, 6, false, 102).code == GestureCode::BootSessionMismatch);
        CHECK(tracker.observe(11, 8, true, 103).code == GestureCode::BootSessionMismatch);
        CHECK(tracker.rejections(GestureCode::BootSessionMismatch) == 2);
        const auto still = tracker.observe(11, 7, true, 105).observation;
        CHECK(still.gesture_id == held.gesture_id && still.onset_pi_us == 100);
        tracker.on_controller_restart(11, 8);  // Confirmed restart advances the boot.
        CHECK(tracker.observe(11, 7, true, 108).code == GestureCode::BootSessionMismatch);
        const auto after = tracker.observe(11, 8, true, 110).observation;
        CHECK(after.gesture_id != 0 && after.gesture_id != held.gesture_id);
        tracker.reset();
        const auto fresh = tracker.observe(11, 9, true, 120).observation;
        CHECK(fresh.gesture_id == 1 && fresh.onset_pi_us == 120);
        for (std::uint32_t id = 12; id <= 14; ++id) {
            CHECK(tracker.observe(id, 1, false, 130).code == GestureCode::Ok);
        }
        CHECK(tracker.observe(15, 1, true, 130).code == GestureCode::ControllerCapacity);
    });

    test("gesture IDs fail explicitly instead of wrapping to zero (F-17)", [] {
        constexpr auto kLast = std::numeric_limits<std::uint32_t>::max();
        ServeGestureTracker tracker(kLast);
        const auto last = tracker.observe(11, 7, true, 100);
        CHECK(last.code == GestureCode::Ok && last.observation.gesture_id == kLast);
        CHECK(tracker.observe(11, 7, false, 105).code == GestureCode::Ok);
        const auto wrapped = tracker.observe(11, 7, true, 110);
        CHECK(wrapped.code == GestureCode::IdsExhausted);
        CHECK(!wrapped.observation.candidate && wrapped.observation.gesture_id == 0);
        CHECK(tracker.rejections(GestureCode::IdsExhausted) == 1);
    });

    test("matched hit routes exactly one feedback command to the source (F-04, F-07, F-10)", [] {
        auto router = started_router();
        UnityStub unity;
        unity.hits.push_back({2, 77});
        CHECK(router.on_input_sent(make_input(1), kT0) == RouteCode::Accepted);
        CHECK(router.on_input_sent(make_input(2), kT0) == RouteCode::Accepted);
        const auto none = router.on_result(unity.process(make_input(1))[0], kT0 + 8000);
        CHECK(none.code == RouteCode::Accepted && !none.feedback);
        const auto hit = router.on_result(unity.process(make_input(2))[0], kT0 + 9000);
        CHECK(hit.code == RouteCode::Accepted && hit.feedback);
        if (hit.feedback) {
            CHECK(hit.feedback->controller_id == 11 && hit.feedback->controller_boot_session == 7);
            CHECK(hit.feedback->sample_id == 2 && hit.feedback->request_sequence == 2);
            CHECK(hit.feedback->contact_id == 77 && hit.feedback->cue == CueKind::Hit);
            CHECK(hit.feedback->deadline_pi_us == kT0 + kDefaultFeedbackExpiryUs);
        }
        const auto& c = router.counters();
        CHECK(c.applied_no_contact == 1 && c.hits_recorded == 1 && c.feedback_routed == 1);
        CHECK(accounted(router) && router.pending() == 0);
    });

    test("completed miss is distinct from no contact and gets its own cue (F-06, F-07)", [] {
        auto router = started_router();
        UnityStub unity;
        unity.misses.push_back({3});
        CHECK(router.on_input_sent(make_input(3), kT0) == RouteCode::Accepted);
        const auto miss = router.on_result(unity.process(make_input(3))[0], kT0 + 5000);
        CHECK(miss.feedback && miss.feedback->cue == CueKind::CompletedMiss);
        CHECK(miss.feedback && miss.feedback->contact_id == 0);
        CHECK(router.counters().completed_misses == 1 && router.counters().hits_recorded == 0);
    });

    test("duplicate result is rejected without a second feedback (F-06, F-10)", [] {
        auto router = started_router();
        UnityStub unity;
        unity.hits.push_back({1, 77});
        CHECK(router.on_input_sent(make_input(1), kT0) == RouteCode::Accepted);
        const auto results = unity.process(make_input(1), Delivery::Duplicate);
        CHECK(results.size() == 2);
        CHECK(router.on_result(results[0], kT0 + 5000).feedback);
        const auto again = router.on_result(results[1], kT0 + 6000);
        CHECK(again.code == RouteCode::ResultNotPending && !again.feedback);
        CHECK(router.counters().feedback_routed == 1 && router.counters().results_rejected == 1);
        CHECK(router.on_input_sent(make_input(1), kT0 + 7000) == RouteCode::ReplayedInput);
    });

    test("two results with the same contact ID route at most one feedback (F-07)", [] {
        auto router = started_router();
        UnityStub unity;
        unity.hits.push_back({1, 77});
        unity.hits.push_back({2, 77});  // Sustained overlap reported twice.
        CHECK(router.on_input_sent(make_input(1), kT0) == RouteCode::Accepted);
        CHECK(router.on_input_sent(make_input(2), kT0) == RouteCode::Accepted);
        CHECK(router.on_result(unity.process(make_input(1))[0], kT0 + 4000).feedback);
        const auto second = router.on_result(unity.process(make_input(2))[0], kT0 + 5000);
        CHECK(second.code == RouteCode::DuplicateContact && !second.feedback);
        const auto& c = router.counters();
        CHECK(c.hits_recorded == 1 && c.duplicate_contacts == 1 && c.feedback_routed == 1);
        CHECK(accounted(router));
    });

    test("late hit is recorded as a game event but produces no feedback (F-06, F-11)", [] {
        auto router = started_router({20000, 100000});
        UnityStub unity;
        unity.hits.push_back({1, 77});
        CHECK(router.on_input_sent(make_input(1), kT0) == RouteCode::Accepted);
        const auto late = router.on_result(unity.process(make_input(1))[0], kT0 + 20001);
        CHECK(late.code == RouteCode::FeedbackExpired && !late.feedback);
        const auto& c = router.counters();
        CHECK(c.hits_recorded == 1 && c.late_no_feedback == 1 && c.feedback_routed == 0);
        bool traced = false;
        for (const auto& record : router.trace().take()) {
            traced = traced ||
                     (record.kind == TraceKind::LateNoFeedback && record.contact_id == 77);
        }
        CHECK(traced);
    });

    test("missing result becomes a counted timeout failure (F-04, F-06)", [] {
        auto router = started_router({50000, 100000});
        UnityStub unity;
        CHECK(router.on_input_sent(make_input(1), kT0) == RouteCode::Accepted);
        CHECK(unity.process(make_input(1), Delivery::Drop).empty());
        CHECK(router.poll_timeouts(kT0 + 99999) == 0);
        CHECK(router.poll_timeouts(kT0 + 100000) == 1);
        CHECK(router.counters().timeouts == 1 && router.pending() == 0 && accounted(router));
        const auto stale = router.on_result(unity.process(make_input(1))[0], kT0 + 120000);
        CHECK(stale.code == RouteCode::ResultNotPending && !stale.feedback);
    });

    test("wrong Unity session and old boot session results are rejected (F-10, F-11, F-20)", [] {
        auto router = started_router();
        UnityStub unity;
        unity.hits.push_back({1, 77});
        unity.hits.push_back({2, 78});
        CHECK(router.on_input_sent(make_input(1), kT0) == RouteCode::Accepted);
        const auto wrong = router.on_result(unity.process(make_input(1), Delivery::WrongSession)[0],
                                            kT0 + 3000);
        CHECK(wrong.code == RouteCode::OldUnitySession && !wrong.feedback);

        CHECK(router.on_input_sent(make_input(2), kT0) == RouteCode::Accepted);
        const auto old_result = unity.process(make_input(2))[0];
        router.on_controller_restart(11, 8, kT0 + 4000);
        CHECK(router.counters().retired == 2);
        const auto old = router.on_result(old_result, kT0 + 5000);
        CHECK(old.code == RouteCode::OldBootSession && !old.feedback);
        CHECK(router.on_input_sent(make_input(3), kT0 + 6000) == RouteCode::BootSessionMismatch);
        CHECK(router.on_input_sent(make_input(3, 11, 1, 8), kT0 + 6000) == RouteCode::Accepted);

        const auto before_restart = unity.process(make_input(3, 11, 1, 8))[0];
        router.on_unity_session_restart(2, kT0 + 7000);
        CHECK(router.counters().retired == 3);
        CHECK(router.on_result(before_restart, kT0 + 8000).code == RouteCode::OldUnitySession);
        CHECK(router.counters().feedback_routed == 0 && accounted(router));
    });

    test("pending overflow and controller overflow are counted failures (F-04, F-06)", [] {
        auto router = started_router();
        for (std::uint64_t sample = 1; sample <= kPendingPerController; ++sample) {
            CHECK(router.on_input_sent(make_input(sample), kT0) == RouteCode::Accepted);
        }
        CHECK(router.on_input_sent(make_input(kPendingPerController + 1), kT0) ==
              RouteCode::PendingOverflow);
        CHECK(router.on_input_sent(make_input(1), kT0) == RouteCode::ReplayedInput);
        for (std::uint32_t controller = 12; controller <= 14; ++controller) {
            CHECK(router.on_input_sent(make_input(1, controller), kT0) == RouteCode::Accepted);
        }
        CHECK(router.on_input_sent(make_input(1, 15), kT0) == RouteCode::ControllerCapacity);
        const auto& c = router.counters();
        CHECK(c.inputs_rejected == 3 && c.inputs_sent == kPendingPerController + 3);
        CHECK(c.by_code[static_cast<std::size_t>(RouteCode::PendingOverflow)] == 1);
        CHECK(accounted(router));
    });

    test("irrelevant serve observation does not reject a valid pose (F-17, F-20)", [] {
        auto router = started_router();
        UnityStub unity;
        unity.phase = GamePhase::Rally;
        ServeGestureTracker tracker;
        auto input = make_input(1, 11, 2);
        input.serve = tracker.observe(11, 7, true, kT0 - 2000).observation;
        CHECK(validate(input) == InputCheck::Ok);
        CHECK(router.on_input_sent(input, kT0) == RouteCode::Accepted);
        const auto rally = unity.process(input)[0];
        CHECK(rally.serve == ServeDisposition::IrrelevantPhase);
        CHECK(rally.disposition == InputDisposition::AppliedNoContact);
        CHECK(rally.gesture_id == input.serve.gesture_id);
        CHECK(router.on_result(rally, kT0 + 3000).code == RouteCode::Accepted);

        unity.phase = GamePhase::Serve;
        CHECK(unity.process(input)[0].serve == ServeDisposition::WrongServer);
        auto server = make_input(2, 12, 1);
        server.serve = tracker.observe(12, 3, true, kT0 - 1500).observation;
        CHECK(unity.process(server)[0].serve == ServeDisposition::Used);
        CHECK(unity.process(server)[0].serve == ServeDisposition::Duplicate);
        CHECK(router.counters().applied_no_contact == 1 && accounted(router));
    });

    test("cue deadline is strict and travels with the feedback command (F-07, F-11)", [] {
        auto router = started_router({20000, 100000});
        UnityStub unity;
        CHECK(router.on_input_sent(make_input(1), kT0) == RouteCode::Accepted);
        CHECK(router.on_input_sent(make_input(2), kT0) == RouteCode::Accepted);
        const auto timely = router.on_result(hit_result(unity, make_input(1), 1), kT0 + 19999);
        CHECK(timely.code == RouteCode::Accepted && timely.feedback);
        CHECK(timely.feedback && timely.feedback->deadline_pi_us == kT0 + 20000);
        const auto boundary = router.on_result(hit_result(unity, make_input(2), 2), kT0 + 20000);
        CHECK(boundary.code == RouteCode::FeedbackExpired && !boundary.feedback);
        CHECK(router.counters().hits_recorded == 2 && router.counters().feedback_routed == 1);
    });

    test("result at the timeout never cues whether poll runs before or after (F-04, F-11)", [] {
        UnityStub unity;
        // Result arrives exactly at the timeout, before any poll.
        auto first = started_router({50000, 100000});
        CHECK(first.on_input_sent(make_input(1), kT0) == RouteCode::Accepted);
        const auto early = first.on_result(hit_result(unity, make_input(1), 1), kT0 + 100000);
        CHECK(early.code == RouteCode::TimedOut && !early.feedback);
        CHECK(first.poll_timeouts(kT0 + 100000) == 0);
        // Poll runs first; the late result then finds nothing pending.
        auto second = started_router({50000, 100000});
        CHECK(second.on_input_sent(make_input(1), kT0) == RouteCode::Accepted);
        CHECK(second.poll_timeouts(kT0 + 100000) == 1);
        const auto late = second.on_result(hit_result(unity, make_input(1), 1), kT0 + 100000);
        CHECK(late.code == RouteCode::ResultNotPending && !late.feedback);
        for (const ResultRouter* router : {&first, &second}) {
            const auto& c = router->counters();
            CHECK(c.timeouts == 1 && c.feedback_routed == 0 && c.hits_recorded == 0);
            CHECK(c.results_accepted == 0 && accounted(*router));
        }
    });

    test("replay fences hold beyond any bounded history (F-06, F-10)", [] {
        auto router = started_router();
        UnityStub unity;
        for (std::uint64_t sample = 1; sample <= 20; ++sample) {
            CHECK(router.on_input_sent(make_input(sample), kT0) == RouteCode::Accepted);
            const auto hit = router.on_result(hit_result(unity, make_input(sample), sample),
                                              kT0 + 1000);
            CHECK(hit.feedback);
        }
        // Contact 1 replayed after 19 newer contacts: no second cue.
        CHECK(router.on_input_sent(make_input(21), kT0) == RouteCode::Accepted);
        const auto replay = router.on_result(hit_result(unity, make_input(21), 1), kT0 + 1000);
        CHECK(replay.code == RouteCode::DuplicateContact && !replay.feedback);
        // An input completed long ago cannot be admitted again.
        CHECK(router.on_input_sent(make_input(1), kT0) == RouteCode::ReplayedInput);
        // A reused transaction key with a changed sample ID is a replay.
        auto changed = make_input(21);
        changed.identity.sample_id = 999;
        CHECK(router.on_input_sent(changed, kT0) == RouteCode::ReplayedInput);
        // A timed-out input cannot be resubmitted.
        CHECK(router.on_input_sent(make_input(22), kT0) == RouteCode::Accepted);
        CHECK(router.poll_timeouts(kT0 + kDefaultResultTimeoutUs) == 1);
        CHECK(router.on_input_sent(make_input(22), kT0 + 200000) == RouteCode::ReplayedInput);
        CHECK(router.counters().feedback_routed == 20 && accounted(router));
    });

    test("prior Pi session, rebind and repeated Unity session are fenced (F-10, F-20)", [] {
        auto router = started_router();
        UnityStub unity;
        auto old_session = make_input(1);
        old_session.identity.pi_session_id = 600;
        CHECK(router.on_input_sent(old_session, kT0) == RouteCode::WrongPiSession);
        CHECK(router.on_input_sent(make_input(1), kT0) == RouteCode::Accepted);
        const auto old_pi = router.on_result(hit_result(unity, old_session, 1), kT0 + 1000);
        CHECK(old_pi.code == RouteCode::WrongPiSession && !old_pi.feedback);
        auto rebound = hit_result(unity, make_input(1), 1);
        rebound.association_version = 2;
        CHECK(router.on_result(rebound, kT0 + 1000).code == RouteCode::IdentityMismatch);
        rebound = hit_result(unity, make_input(1), 1);
        rebound.player_slot = 2;
        CHECK(router.on_result(rebound, kT0 + 1000).code == RouteCode::IdentityMismatch);
        CHECK(router.pending() == 1);

        router.on_association_change(11, 2, 2, kT0 + 2000);  // Rebind retires work.
        CHECK(router.counters().retired == 1 && router.pending() == 0);
        CHECK(router.on_input_sent(make_input(2), kT0 + 3000) == RouteCode::AssociationMismatch);
        auto bound = make_input(2, 11, 2);
        bound.identity.association_version = 2;
        CHECK(router.on_input_sent(bound, kT0 + 3000) == RouteCode::Accepted);
        CHECK(router.on_result(hit_result(unity, bound, 5), kT0 + 4000).feedback);

        const auto next = next_input(bound, 3);
        CHECK(router.on_input_sent(next, kT0 + 5000) == RouteCode::Accepted);
        router.on_unity_session_restart(1, kT0 + 5000);  // Same ID: idempotent.
        CHECK(router.pending() == 1 && router.counters().retired == 1);
        const auto repeated = router.on_result(hit_result(unity, next, 5), kT0 + 6000);
        CHECK(repeated.code == RouteCode::DuplicateContact && !repeated.feedback);
        CHECK(router.counters().feedback_routed == 1 && accounted(router));
    });

    test("malformed result is rejected before it completes the pending input (F-06)", [] {
        auto router = started_router();
        UnityStub unity;
        CHECK(router.on_input_sent(make_input(1), kT0) == RouteCode::Accepted);
        auto bad = unity.process(make_input(1))[0];
        bad.disposition = static_cast<InputDisposition>(42);
        CHECK(router.on_result(bad, kT0 + 1000).code == RouteCode::InvalidResult);
        bad = unity.process(make_input(1))[0];
        bad.serve = static_cast<ServeDisposition>(42);
        CHECK(router.on_result(bad, kT0 + 1000).code == RouteCode::InvalidResult);
        bad = hit_result(unity, make_input(1), 0);  // Hit without a contact identity.
        CHECK(router.on_result(bad, kT0 + 1000).code == RouteCode::InvalidResult);
        bad = unity.process(make_input(1))[0];
        bad.contact_id = 9;  // Fabricated contact on a no-contact result.
        CHECK(router.on_result(bad, kT0 + 1000).code == RouteCode::InvalidResult);
        bad = unity.process(make_input(1))[0];
        bad.feedback_eligible = true;  // No cue exists for AppliedNoContact.
        CHECK(router.on_result(bad, kT0 + 1000).code == RouteCode::InvalidResult);
        CHECK(router.pending() == 1 && router.counters().results_accepted == 0);
        CHECK(router.counters().by_code[static_cast<std::size_t>(RouteCode::InvalidResult)] == 5);
        bool keyed = false;
        for (const auto& record : router.trace().take()) {
            keyed = keyed || (record.kind == TraceKind::ResultRejected &&
                              record.route == RouteCode::InvalidResult && record.run_id == 501 &&
                              record.pi_session_id == 601 && record.unity_session_id == 1);
        }
        CHECK(keyed);
        const auto good = router.on_result(unity.process(make_input(1))[0], kT0 + 2000);
        CHECK(good.code == RouteCode::Accepted && router.pending() == 0 && accounted(router));
    });

    test("timeouts and retirements report every completed identity once (F-04, F-06)", [] {
        ResultRouter router(501, 601);
        // Inputs sent before the first Unity session went to that Unity.
        CHECK(router.on_input_sent(make_input(1), kT0) == RouteCode::Accepted);
        InputList done;
        router.on_unity_session_restart(1, kT0 + 1000, &done);
        CHECK(done.empty() && router.pending() == 1);
        CHECK(router.on_input_sent(make_input(2), kT0 + 2000) == RouteCode::Accepted);
        router.on_unity_session_restart(2, kT0 + 3000, &done);
        CHECK(done.size() == 2 && done[0].request_sequence == 1 && done[1].request_sequence == 2);
        done.clear();
        CHECK(router.on_input_sent(make_input(3), kT0 + 4000) == RouteCode::Accepted);
        CHECK(router.poll_timeouts(kT0 + 4000 + kDefaultResultTimeoutUs, &done) == 1);
        CHECK(done.size() == 1 && done[0].sample_id == 3);
        done.clear();
        CHECK(router.on_input_sent(make_input(4), kT0 + 5000) == RouteCode::Accepted);
        router.on_controller_restart(11, 8, kT0 + 6000, &done);
        CHECK(done.size() == 1 && done[0].controller_boot_session == 7);
        CHECK(router.pending() == 0 && accounted(router));
    });

    test("trace ring overwrites oldest records and counts loss without blocking (F-06)", [] {
        TraceRing ring;
        for (std::uint64_t i = 0; i < kTraceCapacity + 5; ++i) {
            TraceRecord record;
            record.sample_id = i;
            ring.push(record);
        }
        CHECK(ring.records_lost() == 5);
        const auto records = ring.take();
        CHECK(records.size() == kTraceCapacity && records[0].sample_id == 5);
        CHECK(records[kTraceCapacity - 1].sample_id == kTraceCapacity + 4);
        CHECK(ring.take().empty());
    });

    std::printf("%d/%d racket input checks passed\n", cases - failed_cases, cases);
    return failed_cases == 0 ? 0 : 1;
}
