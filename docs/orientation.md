# Physics engine orientation

[Repository home](../README.md) · [Local workflow](workflow.md) · [Current project status](https://github.com/motion-tennis/documentation/blob/main/docs/project-status.md) · [Shared stages](https://github.com/motion-tennis/documentation/blob/main/docs/project-stages.md)

## Purpose and ownership

This component runs on the available Raspberry Pi 3 Model B. Under [ADR 0014](https://github.com/motion-tennis/documentation/blob/main/docs/adr/0014-unity-ball-authority-and-pi-racket-input.md) and the [successor contract](https://github.com/motion-tennis/documentation/blob/main/docs/unity-authority-contract.md) (user decision 2026-12-02) it fuses controller samples and webcam pose into a calibrated racket pose, recognizes serve motion, sends both together to Unity, owns runtime source-to-Pi clock mappings and routes Unity's correlated result as feedback to the originating ESP32. Camera inference and rendering stay on the laptop.

| Input/output | Responsibility |
| --- | --- |
| Controller samples and pose observations | Validate identity, calibration, capture age and uncertainty; preserve per-source/sample/frame provenance and bounded histories |
| Setup and control | Own confirmed controller/person/team associations and readiness; coordinate source-to-Pi clock mapping |
| `racket_input` to Unity (proposed) | One correlated input per source sample with racket pose and serve observation |
| `input_result` from Unity (proposed) | Route one feedback per contact to the originating controller; late or expired results never actuate |
| Trace | Retain local deadlines and failure accounting; export diagnostic evidence asynchronously |

Unity alone decides ball motion, ball-racket contact and whether a serve observation is useful. The Pi must not compute a competing ball trajectory or declare a hit. Avatar movement, scoring and complete-match ownership are open. Wire version `0.4` is only proposed. The independent IMU threshold marker is diagnostic and never gates the continuous 200 Hz controller stream.

## What exists and what remains open

The S1 batch core (2026-11-05) and typed tracking consumer (2026-11-11) are the **historical v0.3 baseline**: a C++20/CMake build, deterministic ball/avatar integration, the query/commit state machine with fake adapters and host fixtures; see [S1 batch core](s1-batch-core.md) and [tracking consumer](s1-tracking-consumer.md). The tracking consumer remains the fusion input path. The successor racket-input slice, its dependency-free codec, simple fusion and the `pi_node` runtime are described in [S1 racket input](s1-racket-input.md) and the [integration test runbook](integration-test.md); they are checked on a host only. There is no clock mapping or measured Pi build yet, and a verified 64-bit Pi OS profile remains proposed. Hardware availability does not establish timing capacity. Reinspect current files for each task and use the [central status](https://github.com/motion-tennis/documentation/blob/main/docs/project-status.md) for project progress.

The v0.3 schema, profile and fixtures in the [S0 baseline](https://github.com/motion-tennis/documentation/blob/main/docs/s0-baseline.md) are kept as a reproducible baseline; the [component review](s0-contract-review.md) records its invariants. Do not invent private fields, reinterpret v0.3 bytes as the successor model or silently change the continuous input/timing profile.

## Reading order

1. Read [project status](https://github.com/motion-tennis/documentation/blob/main/docs/project-status.md), [stage gates](https://github.com/motion-tennis/documentation/blob/main/docs/project-stages.md) and the [task/handoff process](https://github.com/motion-tennis/documentation/blob/main/docs/contribution-workflow.md) to identify the authorized slice.
2. Read this page, [local workflow](workflow.md) and the [README](../README.md).
3. Read the [physics design](https://github.com/motion-tennis/documentation/blob/main/docs/physics.md), [gameplay](https://github.com/motion-tennis/documentation/blob/main/docs/gameplay.md), [assignment](https://github.com/motion-tennis/documentation/blob/main/docs/player-assignment.md) and [coordinates/time](https://github.com/motion-tennis/documentation/blob/main/docs/coordinates-and-time.md).
4. Read the assigned [protocol](https://github.com/motion-tennis/documentation/blob/main/docs/protocol.md)/[schema](https://github.com/motion-tennis/documentation/blob/main/spec/motion.proto)/[profile](https://github.com/motion-tennis/documentation/blob/main/spec/reference-profile.json) boundary, [timing](https://github.com/motion-tennis/documentation/blob/main/docs/timing.md) and [debug evidence](https://github.com/motion-tennis/documentation/blob/main/docs/debugging.md).

## Bounded task options

Select one deliverable authorized by central status: for example fake Unity/pose/controller adapter contracts, racket-input and serve-observation fixtures, correlation/feedback/failure-accounting cases, or fusion input handling. Keep contract and planning tasks separate from transport or fusion code. Shared-schema changes need an explicitly coordinated documentation-repository scope.

## Checks available now

From this repository, the S1 fixtures build and run with the CMake/CTest commands in the [S1 batch core](s1-batch-core.md#build-and-checks) record, and `git diff --check` checks tracked-change whitespace. Inspect new files for trailing whitespace and final newlines separately. With the documentation checkout available, run its existing checker there: `python3 scripts/check_docs.py`. It checks supported local documentation constraints, not Pi capacity, clock accuracy, fusion quality or protocol interoperability. Further build/test commands must accompany the implementation that makes them valid.
