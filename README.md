# Motion Tennis Physics Engine

The Pi component of **Motion Tennis**, a doubles tennis demonstrator for four people in two fixed teams. It runs on the available **Raspberry Pi 3 Model B**. It fuses wireless controller (IMU) measurements with laptop webcam pose into a calibrated racket pose, recognizes serve motion, and sends both together to Unity. Unity determines ball position, ball-racket contact and whether a serve observation is useful; the Pi routes Unity's correlated result back to the originating ESP32 as feedback.

This follows [ADR 0014](https://github.com/motion-tennis/documentation/blob/main/docs/adr/0014-unity-ball-authority-and-pi-racket-input.md) and the [successor contract](https://github.com/motion-tennis/documentation/blob/main/docs/unity-authority-contract.md), selected by the project user on 2026-12-02. The wire version `0.4` is only proposed; no successor schema exists yet. Avatar movement, scoring and complete-match ownership are **open**, not decided.

Start with [repository orientation](docs/orientation.md), [staged workflow](docs/workflow.md) and the canonical [current project status](https://github.com/motion-tennis/documentation/blob/main/docs/project-status.md). This README describes the intended component; it does not authorize implementing every planned feature at once. [AGENTS.md](AGENTS.md) defines local contributor boundaries.

The current S1 slice is the Pi racket-input path described in [S1 racket input](docs/s1-racket-input.md), with the `pi_node` runtime and the [integration test runbook](docs/integration-test.md). The [offline tracking consumer](docs/s1-tracking-consumer.md) (clock-mapped, binding-checked) is not yet used by `pi_node`, which reads camera frames directly without a clock map. The [S1 batch core](docs/s1-batch-core.md) and [S0 review](docs/s0-contract-review.md) are the historical v0.3 baseline.

## Status and execution environment

| Status | Meaning |
| --- | --- |
| **Implemented** | Historical v0.3 baseline: S1 C++20/CMake batch core (ball simulation, query/commit) and typed tracking consumer with binding/map/quality validation and loss/restart fences, checked by host fixtures. Successor path: `racket_input` types and result router, a dependency-free Protobuf codec (v0.3 controller/camera, proposed v0.4 Unity), simple fusion and the `pi_node` runtime with Python simulators, checked on a host only. Clock mapping, calibration and a measured Pi 3 build remain open. |
| **Agreed design** | Pi = sensor fusion, calibrated racket pose, serve-motion recognition and feedback routing; Unity = ball motion, ball-racket contact and contextual serve acceptance; four wireless battery controllers; webcam-first calibrated 2.5D input |
| **Proposed** | Successor wire version `0.4` and the `racket_input` / `input_result` messages; native C++20/CMake on 64-bit Raspberry Pi OS Lite with bounded buffers, nonblocking I/O and immediate per-sample sending |
| **Open** | Avatar movement, scoring and complete-match ownership; verified OS/kernel/toolchain versions, calibrated error thresholds, measured Pi capacity |

The Pi 3 Model B is confirmed hardware; its ability to meet the proposed targets is not confirmed. Keep camera inference, rendering and critical-path disk logging off the Pi. Baseline A uses an external AP and wired Pi/laptop. Planned variant B runs the controller hotspot on the Pi while the laptop remains wired; measure the additional wireless/AP workload alongside physics. The [A/B comparison](https://github.com/motion-tennis/documentation/blob/main/docs/networking.md#external-ap-versus-pi-hotspot-comparison) keeps all application traffic, scheduling policies and markers unchanged and requires verified interface/control/debug reachability. See [master plan](https://github.com/motion-tennis/documentation/blob/main/docs/master-plan.md) and [hardware](https://github.com/motion-tennis/documentation/blob/main/docs/hardware.md).

## Responsibilities and fusion boundary

| Component | Responsibility |
| --- | --- |
| ESP32 | Regular IMU acquisition, source transaction IDs, local timeouts and safe feedback output |
| Pi (this repository) | Controller/person association, clock mapping, IMU and camera-pose fusion, calibrated racket pose, serve-motion recognition, one correlated `racket_input` per source sample to Unity, routing of Unity's `input_result` as feedback to the originating ESP32, trace and failure accounting |
| Unity | Ball position and motion, ball-racket contact, contextual serve acceptance, identified results |
| Open | Avatar movement, scoring and complete-match ownership |

The Pi must not compute a competing ball trajectory or declare a hit. A serve observation is not an instruction to serve; Unity may disregard it without invalidating the racket pose. Each Unity contact yields one feedback to the originating controller; a late or expired result never actuates, and every input, result and failure is counted. The controller's [independent threshold marker](https://github.com/motion-tennis/documentation/blob/main/docs/imu-trigger-markers.md) is joined to traces asynchronously and never changes sending, priority or gameplay decisions.

Retain 256 IMU samples/controller and eight pose frames/person. Align each delayed camera observation to historical IMU samples near its capture time and keep sample IDs, pose frame, association/calibration and uncertainty in the trace. Never pretend a recent network arrival is a recent exposure.

The local racket estimate is explicitly `plane_2_5d`, obtained from calibrated wrist/body-reference observations at a physical station. Physical station positions do not become virtual avatar roots. Use bounded local-motion prediction; do not double-integrate acceleration into long-term position or claim that six-axis IMU data observes absolute yaw or webcam data measures free-space wrist depth. See [fusion design](https://github.com/motion-tennis/documentation/blob/main/docs/physics.md) and [coordinates/time](https://github.com/motion-tennis/documentation/blob/main/docs/coordinates-and-time.md); the physics design predates ADR 0014 and its Pi ball/contact parts are superseded.

## Pi reference clock mapping

The [agreed clock design](https://github.com/motion-tennis/documentation/blob/main/docs/coordinates-and-time.md#pi-reference-clock-mapping), recorded in [ADR 0009](https://github.com/motion-tennis/documentation/blob/main/docs/adr/0009-pi-reference-clock-mapping.md), makes one declared Pi monotonic domain the reference. Physics coordinates four-timestamp `ClockExchange` over existing TCP control connections, fits source offset and drift as `T_pi = a * t_source + b`, and owns validity/readiness decisions. Preserve raw exchange timestamps and clock/session identities; native clocks are never stepped. Publish immutable mapping versions with uncertainty, validity and reference epochs. A Pi restart starts a new reference epoch and invalidates all live mappings; a source restart invalidates that source's mapping. Unknown, expired or insufficiently accurate mappings fail freshness/alignment gates. Estimation and publication are not implemented.

## Historical v0.3 baseline

The accepted v0.3 contract (`motion.v03`, `0.3-proposed`, `webcam-pi3-doubles-v3`) made the Pi the ball, rules and score authority with a per-transaction `ball_state_request` / `ball_state_response`, ordered atomic `state_update` against a base version, and `feedback_result` after commit. ADR 0014 supersedes that ball authority for the successor design but keeps the v0.3 schema, profile, fixtures and the S1 batch core as a reproducible baseline. Do not reinterpret v0.3 bytes as the successor model. Details, limits and evidence are in [S1 batch core](docs/s1-batch-core.md), the [S0 review](docs/s0-contract-review.md) and the [S0 baseline](https://github.com/motion-tennis/documentation/blob/main/docs/s0-baseline.md).

Still valid on the successor path: 200 Hz controller streams (800 transactions/s for four controllers), bounded queues, local 50 ms transaction expiry, candidate freshness gates (IMU age 30 ms, pose age 80 ms, historical alignment 25 ms, prediction 50 ms, clock uncertainty 2 ms/source, camera timestamp uncertainty 8 ms) and the [reference profile](https://github.com/motion-tennis/documentation/blob/main/spec/reference-profile.json). Successor latency and capacity targets are not established; see [timing](https://github.com/motion-tennis/documentation/blob/main/docs/timing.md).

| Direction | Interface | Component |
| --- | --- | --- |
| Input / output | `controller_input` on UDP 41000 / feedback to negotiated endpoint | ESP32 controllers |
| Input | Per-person `skeleton_frame` and `frame_status` on UDP 41020 | Windows tracking service |
| Output / input | `racket_input` + `pi_status` to UDP 41050 / `input_result` on UDP 41051 (proposed v0.4, [`proto/motion_v04.proto`](proto/motion_v04.proto)) | Unity |
| Control | TCP 41040 locally, plus game/tracking control connections | Setup, pairing, clock mapping and recovery |
| Diagnostics | Buffered stage records, queue/skip/error counters | `debug-units` |

## Prerequisites and setup

The S1 code needs a C++20 compiler and CMake 3.20+; it has no external dependencies (the Protobuf codec is hand-written). `pi_node` uses Linux sockets. The verified host toolchain is recorded in [S1 batch core](docs/s1-batch-core.md#build-and-checks). A verified Pi OS profile remains open. The Python simulators in `tools/` need Python 3 with `protobuf` and `grpcio-tools`.

Clone using the verified remote:

```sh
git clone git@github.com:motion-tennis/motion-tennis-physics-engine.git
cd motion-tennis-physics-engine
```

Configured GitHub access is required.

## Run the Pi node

Build as above, then start the node with one `--controller ID:SLOT:PERSON:HAND` per controller (`PERSON` 0 = no camera):

```sh
./build/pi_node --unity-host <unity-laptop-ip> --controller 1:1:1:R --journal pi_journal.csv
```

It receives `controller_input` on UDP 41000 and camera frames on UDP 41020, sends one proposed v0.4 `racket_input` per sample and a `pi_status` every 100 ms to Unity on UDP 41050, receives `input_result` on UDP 41051 and answers every controller sample with exactly one v0.3 `feedback_result`. Without Unity or controllers use the simulators (`pip install -r tools/requirements.txt`): `tools/fake_unity.py`, `tools/fake_controller.py`, `tools/fake_camera.py`. Ports, the test plan, what Unity must implement and the known limits are in the [integration test runbook](docs/integration-test.md). Planned modules are nonblocking transport/control, bounded input histories, association/calibration, time mapping, fusion, racket pose and serve-motion recognition, `racket_input`/`input_result` handling, feedback routing and trace export. Add actual manifests, source paths and commands when implemented. Follow the [integrated startup plan](https://github.com/motion-tennis/documentation/blob/main/docs/development.md).

## Planned smoke test and current checks

These planned checks span future stages. Select one authorized slice through the [workflow](docs/workflow.md); they are not a single current implementation task.

Start with synthetic controller/pose streams and a fake Unity adapter. Trace each source sample through one correlated `racket_input`, its `input_result` and at most one feedback per contact, including late/expired results, duplicates, restarts, queue overflow and explicit failures. Integrate real sensors using the [one-to-four-controller matrix](https://github.com/motion-tennis/documentation/blob/main/docs/testing.md); only the four-player case is a normal doubles match. Avatar, scoring and match checks wait for the open ownership decision.

No hardware tests have run. Current checks are the S1 host fixtures and the whitespace check:

```sh
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build
ctest --test-dir build --output-on-failure
git diff --check
```

The historical CTest targets run 26 batch-core checks, 34 tracking-bridge checks and the [shared game fixture producer](docs/s1-batch-core.md#shared-physics-and-game-fixture); the successor targets run 20 racket-input, 7 wire-codec and 15 Pi-node checks (see [S1 racket input](docs/s1-racket-input.md#build-and-test)). See the [core evidence boundary](docs/s1-batch-core.md#limits-and-evidence-boundary) and the [tracking consumer check](docs/s1-tracking-consumer.md#validation-and-handoff) for the host fixture scope.

Use the central [development checker](https://github.com/motion-tennis/documentation/blob/main/docs/development.md) for cross-repository links. The [debug specification](https://github.com/motion-tennis/documentation/blob/main/docs/debugging.md) covers correlated traces, packet evidence, failure denominators and replay; synthetic checks do not establish runtime performance.

## Layout, limitations, and contribution

```text
README.md            Component reference profile and implementation status
AGENTS.md            Contributor scope and contract rules
docs/orientation.md  Role, reading order and bounded entry tasks
docs/workflow.md     Local contribution to shared stages and handoffs
docs/s1-batch-core.md Historical v0.3 batch-core evidence, limits and handoff
docs/s1-tracking-consumer.md Typed tracking bridge (fusion input path), validation evidence
docs/s1-racket-input.md Current S1 racket-input slice, reply mapping and evidence
docs/integration-test.md Runbook for the Pi/controller/Unity integration test
CMakeLists.txt       C++20 build of the core, codec, Pi node, fakes and fixtures
include/, src/       Batch core, racket input/router, wire codec, fusion and Pi node
apps/pi_node.cpp     Pi node command line
proto/               Pinned v0.3 schema copy and the proposed v0.4 Pi/Unity schema
tools/               Python simulators (fake Unity, controller, camera)
tests/               S1 acceptance fixtures and Pi node checks
LICENSE              Existing MIT license
```

The historical batch core uses placeholder ball/avatar physics and scripted contacts. Clock-map validity and uncertainty are checked against caller-installed evidence. Clock fitting, measured timing and clock accuracy, calibrated geometry, heading drift and four-player capacity remain acceptance gates. See [open decisions](https://github.com/motion-tennis/documentation/blob/main/docs/roadmap.md).

All project edits must be in English, including code, identifiers, comments, docstrings, examples and diagrams. New C/C++ comments use `//`. Keep the shared schema/profile, architecture and related README contracts consistent.

Related repositories: [documentation](https://github.com/motion-tennis/documentation), [controller](https://github.com/motion-tennis/motion-tennis-controller), [camera tracking](https://github.com/motion-tennis/motion-tennis-camera-tracking), [game engine](https://github.com/motion-tennis/motion-tennis-game-engine), and [debug-units](https://github.com/motion-tennis/debug-units).

Licensed under the [MIT License](LICENSE), copyright 2026 Viktor Hofer. Preserve this attribution.
