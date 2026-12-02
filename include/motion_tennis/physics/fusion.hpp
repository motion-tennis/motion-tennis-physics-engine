#pragma once

#include <cstdint>

#include "motion_tennis/physics/racket_input.hpp"
#include "motion_tennis/physics/wire_codec.hpp"

// Simple, honest racket fusion for the Pi node (integration-test version).
//
// Body-local frame (right-handed like the world frame): origin between the
// shoulders of the calibrated player, x to the player's right, y up, z to the
// player's back. Forward reach is therefore negative z. For a near-end player
// facing the net this frame has the same axes as the world frame.
//
// - Orientation: gyro integration with accelerometer gravity correction
//   (Mahony-style complementary filter). Roll/pitch are observable from
//   gravity; yaw is only relative to the controller's start pose and drifts.
//   The sensor mounting is not calibrated: sensor axes are taken as racket axes.
// - Grip position: camera wrist joint relative to the shoulder midpoint,
//   scaled by a configured shoulder width (2.5D, no measured depth). z is a
//   configured constant.
// - Serve: placeholder detector, racket axis raised above an angle for a hold
//   time. It is only an observation; Unity decides.
namespace motion_tennis::physics::successor {

inline constexpr float kStandardGravity = 9.80665f;
// COCO keypoint indices used for the grip.
inline constexpr std::uint32_t kCocoLeftShoulder = 5;
inline constexpr std::uint32_t kCocoRightShoulder = 6;
inline constexpr std::uint32_t kCocoLeftWrist = 9;
inline constexpr std::uint32_t kCocoRightWrist = 10;

// Placeholder values, to be calibrated per player and controller.
inline constexpr float kDefaultGravityGain = 1.0f;          // Correction gain [1/s].
inline constexpr float kDefaultShoulderWidthM = 0.40f;
inline constexpr float kDefaultGripForwardM = 0.35f;        // Reported as z = -0.35 m.
inline constexpr float kDefaultMinJointScore = 0.3f;
inline constexpr std::uint64_t kDefaultMaxCameraAgeUs = 80000;
inline constexpr float kDefaultServeRaiseDeg = 60.0f;
inline constexpr std::uint64_t kDefaultServeHoldUs = 150000;
// Gyro integration is skipped across controller-clock gaps longer than this.
inline constexpr std::uint64_t kMaxIntegrationGapUs = 100000;

struct FusionConfig {
    float gravity_gain = kDefaultGravityGain;
    float shoulder_width_m = kDefaultShoulderWidthM;
    float grip_forward_m = kDefaultGripForwardM;
    float min_joint_score = kDefaultMinJointScore;
    std::uint64_t max_camera_age_us = kDefaultMaxCameraAgeUs;
    Vec3 racket_axis_sensor{1.0f, 0.0f, 0.0f};  // Sensor axis along the handle.
    float serve_raise_deg = kDefaultServeRaiseDeg;
    std::uint64_t serve_hold_us = kDefaultServeHoldUs;
};

Quat multiply(const Quat& a, const Quat& b);
Quat conjugate(const Quat& q);
Vec3 rotate(const Quat& q, const Vec3& v);

class OrientationFilter {
public:
    // specific_force in m/s^2 (points up at rest), gyro in rad/s, both in the
    // sensor frame; source_us is the controller clock. The first sample with a
    // plausible gravity magnitude initializes roll/pitch with zero yaw.
    void update(const Vec3& specific_force, const Vec3& gyro, std::uint64_t source_us,
                float gravity_gain);
    void reset() { *this = OrientationFilter{}; }
    bool valid() const { return initialized_; }
    // Rotation from the sensor frame into the body-local frame.
    const Quat& orientation() const { return q_; }

private:
    bool initialized_ = false;
    Quat q_;
    std::uint64_t last_source_us_ = 0;
};

// Body-local grip position from one skeleton frame, or false if the needed
// joints are missing, low-scored or degenerate.
bool grip_from_skeleton(const wire::SkeletonFrame& frame, bool right_handed,
                        const FusionConfig& config, Vec3& position_m);

// True while the racket axis has stayed at least serve_raise_deg above the
// horizontal for serve_hold_us.
class ServeDetector {
public:
    bool update(const OrientationFilter& filter, std::uint64_t now_pi_us,
                const FusionConfig& config);
    void reset() { *this = ServeDetector{}; }

private:
    bool raised_ = false;
    std::uint64_t raised_since_us_ = 0;
};

}  // namespace motion_tennis::physics::successor
