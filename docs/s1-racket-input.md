# Pi racket input and Unity result routing (ADR 0014 slice)

[Orientation](orientation.md) · [Integration test runbook](integration-test.md) · [ADR 0014](https://github.com/motion-tennis/documentation/blob/main/docs/adr/0014-unity-ball-authority-and-pi-racket-input.md) · [Successor contract](https://github.com/motion-tennis/documentation/blob/main/docs/unity-authority-contract.md)

**Agreed:** Unity owns ball position and ball-racket contact. The Pi sends calibrated racket pose and a recognized serve observation together in one `racket_input` per source sample, receives Unity's `input_result` and routes eligible feedback once to the originating ESP32. The Pi never decides hits. Game-team answers of 2026-12-02: Unity also owns avatar movement, scoring, the match and serve decisions; it wants the grip position (3D game), answers every message, runs at frame rate and detects hits by collision; no clock sync; status every 100 ms is enough; control commands are undecided. Controller team: every controller sample gets exactly one reply.
**Proposed:** the wire version `0.4` in [`proto/motion_v04.proto`](../proto/motion_v04.proto), a physics sub-team proposal of 2026-12-02 to be confirmed by the game team at the integration test; not centrally agreed.
**Implemented:** C++20 types, router, a dependency-free Protobuf codec, simple fusion, the `pi_node` runtime, Python simulators and host checks. The v0.3 batch core and tracking bridge remain the unchanged historical baseline.

## What exists

| Item | Location | Purpose |
| --- | --- | --- |
| `RacketInput`, `validate()` | `include/motion_tennis/physics/racket_input.hpp` | Proposed v0.4 model: identity, timing (Pi receive/fusion times, unmapped IMU time), body-local grip position with `position_valid`/`depth_measured`, orientation with `orientation_valid`, body-frame angular velocity, quality, serve observation. A camera-less sample is a valid input with `position_valid` false |
| `ServeGestureTracker` | same | Session-scoped gesture IDs from a detector boolean; same ID while held, new ID after rearm; other-boot samples rejected; explicit `IdsExhausted` |
| `ResultRouter` | `src/racket_input.cpp` | Bounded pending work (4 controllers x 16 inputs: 200 Hz x 50 ms fits), Pi/Unity/boot/association fences, monotonic replay fences, result validation, cue cutoff and timeout, restart retirement. Timeouts and retirements report the completed identities so every sample can be answered |
| Wire codec | `include/motion_tennis/physics/wire_codec.hpp`, `src/wire_codec.cpp` | Protobuf varint/fixed32/length-delimited, unknown fields skipped, strict bounds (1200 bytes, 17 joints), counted `WireError` reasons. Decodes v0.3 `controller_input`, `skeleton_frame`, `frame_status`; encodes v0.3 `feedback_result`; encodes/decodes v0.4 |
| Fusion | `include/motion_tennis/physics/fusion.hpp`, `src/fusion.cpp` | Complementary orientation filter (gyro + gravity correction, relative yaw), 2.5D grip from camera wrist and shoulders, placeholder serve detector |
| `PiNode`, `pi_node` | `include/motion_tennis/physics/pi_node.hpp`, `src/pi_node.cpp`, `apps/pi_node.cpp` | One `poll()` loop: sample -> fuse -> `racket_input` to Unity immediately -> route `input_result` -> exactly one `feedback_result` per sample; status every 100 ms; optional CSV journal |
| Simulators | `tools/fake_unity.py`, `tools/fake_controller.py`, `tools/fake_camera.py` | Test-day stand-ins; `fake_unity.py` is the reference for the game team |
| `UnityStub` | `tests/unity_stub.hpp` | Scripted hits/misses and serve context for router tests |

## Reply mapping (one v0.3 `feedback_result` per controller sample)

| Case | `outcome` | Cue |
| --- | --- | --- |
| Unity `APPLIED_NO_CONTACT` | `MISS` (committed) | none |
| Unity `HIT` | `HIT` (committed) | `CUE_HIT`, eligible only if Unity marked it eligible, the contact is new and the Pi cutoff (40 ms after Pi receive) has not passed, checked at result receipt and again right before sending |
| Unity `COMPLETED_MISS` | `MISS` (committed) | `CUE_MISS`, eligible under the same rules |
| Unity `INVALID_INPUT` / `TECHNICAL_FAILURE` | `INVALID_INPUT` / `INTERNAL_ERROR` | none |
| No result 40 ms after Pi receive | `TIMEOUT` | none |
| Unity or controller restart with the input pending | `INTERNAL_ERROR` | none |
| Pi node stopping (Ctrl+C, `--duration-s`) with the input pending | `TIMEOUT` | none |
| Locally rejected: invalid / pending full / unconfigured controller | `INVALID_INPUT` / `OVERLOADED` / `INVALID_INPUT`; never sent to Unity | none |
| Repeated or older transaction key (duplicate datagram, retry, reordering) of the current boot session, or any key of a retired boot session | no reply (counted `duplicate_inputs` / `stale_session_samples`); the first reply for that key stands | none |
| Duplicate or late Unity result | no second reply | none |

Cue IDs come from one Pi-session sequence for hits and misses: 24 random high bits chosen at Pi start and a 32-bit counter (below 2^56). The controller suppresses recently applied cue IDs, so IDs must not repeat across Pi restarts or Unity sessions. Unity's `contact_id` stays in the Pi journal (`contact_id` column). A new Unity session is accepted only from a result for this Pi session that answers a pending input; other results are counted (`unity_session_unverified`) and change nothing.

Undecodable datagrams (no transaction to address) and repeated keys get no reply; they are counted. The node invariant is `samples_answerable` (distinct transaction keys) `== replies_sent + reply_send_errors + open replies`, and the router invariant `inputs_sent == results_accepted + timeouts + retired + pending` still holds.

## Build and test

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
ctest --test-dir build --output-on-failure
```

`racket_input_tests` (20 cases) names each case after the contract requirement it supports (F-04, F-06, F-07, F-10, F-11, F-17, F-20). `wire_codec_tests` (7 cases) compares against golden bytes from the official Python Protobuf encoder, rejects truncated, oversized, wrong-version, wrong-type and out-of-range input and survives 20000 bit-flipped or random datagrams. `pi_node_tests` (15 cases) checks the fusion math and runs a `PiNode` against a fake controller and a fake Unity over loopback UDP: one reply per sample, exactly one eligible cue per contact, `TIMEOUT` for a missing result, ignored late and duplicate results, camera position freshness, Unity and controller restarts, duplicate and older transaction keys (no second reply), foreign or unmatched Unity results (no session change), Pi-session cue IDs, unknown controllers and garbage, status messages, and stop answering every open sample once. The localhost smoke test with the Python simulators is recorded in the [runbook](integration-test.md#localhost-smoke-test-host-2026-12-02). Passing these host checks is not successor integration acceptance (IT-U01..IT-U07).

## Decisions that need team confirmation

- Every v0.4 message and field, the ports 41050/41051 and the reply mapping above.
- Body-local grip frame: origin between the shoulders, x right, y up and **z backward** (right-handed like the world frame; forward reach is negative z). The request asked for "z forward" together with a right-handed frame, which is not possible at the same time; the right-handed convention was kept.
- Identifiers are 56-bit unsigned integers; the controller's 16-byte boot session is mapped to its first seven bytes.
- `run_id` 1, `association_version` 1 and `calibration_id` 1 are static until control commands exist.
- The Pi result timeout and cue cutoff (both 40 ms) are measured from Pi receive time, without a clock map. See the runbook for the consequence on controller-side `late` counts.
- The first Unity session retires nothing; a later new session retires all pending inputs.
- Unity contact IDs strictly increase within a Unity session; a lower or repeated contact ID gets no cue.
- The Pi rejects invalid input locally instead of forwarding it; Unity still validates and may return `INVALID_INPUT`.

## Limits and deferred work

- No Pi 3 build, timing or load evidence; no Wi-Fi, real ESP32 or real Unity run yet.
- The clock-mapped [tracking bridge](s1-tracking-consumer.md) is not used: it needs clock maps and confirmed bindings that do not exist yet, so `pi_node` reads camera frames directly.
- No clock mapping; camera age is arrival age; yaw is relative and drifts; depth is a constant; no linear velocity; uncalibrated sensor mounting; placeholder serve detector.
- No control commands (association, calibration, start/stop); static command-line mapping.
- The journal is written from the loop (at most every 100 ms); acceptable only for tests.
- Avatar locomotion, scoring and match ownership now belong to Unity per the game team's answers; the central status has not recorded that yet.
