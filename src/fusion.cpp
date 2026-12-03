#include "motion_tennis/physics/fusion.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace motion_tennis::physics::successor {
namespace {

constexpr Vec3 kUp{0.0f, 1.0f, 0.0f};

float dot(const Vec3& a, const Vec3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
Vec3 cross(const Vec3& a, const Vec3& b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
float length(const Vec3& v) { return std::sqrt(dot(v, v)); }
Vec3 scale(const Vec3& v, float s) { return {v.x * s, v.y * s, v.z * s}; }

Quat normalize(const Quat& q) {
    const float n = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
    if (n <= 0.0f || !std::isfinite(n)) return Quat{};
    return {q.x / n, q.y / n, q.z / n, q.w / n};
}

// Smallest rotation taking unit vector a onto unit vector b.
Quat shortest_arc(const Vec3& a, const Vec3& b) {
    const float d = dot(a, b);
    if (d < -0.9999f) {
        // Opposite vectors: rotate 180 degrees about any perpendicular axis.
        Vec3 axis = cross({1.0f, 0.0f, 0.0f}, a);
        if (length(axis) < 1e-3f) axis = cross({0.0f, 0.0f, 1.0f}, a);
        axis = scale(axis, 1.0f / length(axis));
        return {axis.x, axis.y, axis.z, 0.0f};
    }
    const Vec3 c = cross(a, b);
    return normalize({c.x, c.y, c.z, 1.0f + d});
}

bool plausible_gravity(float magnitude, float tolerance) {
    return std::fabs(magnitude - kStandardGravity) <= tolerance * kStandardGravity;
}

const wire::Joint2D* find_joint(const wire::SkeletonFrame& frame, std::uint32_t index,
                                float min_score) {
    for (const auto& joint : frame.joints) {
        if (joint.coco_joint_index != index) continue;
        const bool tracked = joint.state == wire::kTracked || joint.state == wire::kInferred;
        if (!tracked || joint.score < min_score || !std::isfinite(joint.x_normalized) ||
            !std::isfinite(joint.y_normalized)) {
            return nullptr;
        }
        return &joint;
    }
    return nullptr;
}

}  // namespace

Quat multiply(const Quat& a, const Quat& b) {
    return {a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
            a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
            a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
            a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z};
}

Quat conjugate(const Quat& q) { return {-q.x, -q.y, -q.z, q.w}; }

Vec3 rotate(const Quat& q, const Vec3& v) {
    // v' = v + 2w(u x v) + 2u x (u x v) with u = (x, y, z).
    const Vec3 u{q.x, q.y, q.z};
    const Vec3 t = scale(cross(u, v), 2.0f);
    const Vec3 c = cross(u, t);
    return {v.x + q.w * t.x + c.x, v.y + q.w * t.y + c.y, v.z + q.w * t.z + c.z};
}

void OrientationFilter::update(const Vec3& specific_force, const Vec3& gyro,
                               std::uint64_t source_us, float gravity_gain) {
    const float magnitude = length(specific_force);
    if (!std::isfinite(magnitude) || !std::isfinite(length(gyro))) return;
    if (!initialized_) {
        if (!plausible_gravity(magnitude, 0.5f)) return;
        q_ = shortest_arc(scale(specific_force, 1.0f / magnitude), kUp);
        initialized_ = true;
        last_source_us_ = source_us;
        return;
    }
    const bool step = source_us > last_source_us_ &&
                      source_us - last_source_us_ <= kMaxIntegrationGapUs;
    const float dt = step ? static_cast<float>(source_us - last_source_us_) * 1e-6f : 0.0f;
    last_source_us_ = source_us;

    Vec3 omega = gyro;
    // Only trust the accelerometer as a gravity reference near 1 g.
    if (plausible_gravity(magnitude, 0.2f)) {
        const Vec3 measured_up = scale(specific_force, 1.0f / magnitude);
        const Vec3 estimated_up = rotate(conjugate(q_), kUp);
        const Vec3 error = cross(measured_up, estimated_up);
        omega = {omega.x + gravity_gain * error.x, omega.y + gravity_gain * error.y,
                 omega.z + gravity_gain * error.z};
    }
    const Vec3 half = scale(omega, 0.5f * dt);
    q_ = normalize(multiply(q_, Quat{half.x, half.y, half.z, 1.0f}));
}

bool grip_from_skeleton(const wire::SkeletonFrame& frame, bool right_handed,
                        const FusionConfig& config, Vec3& position_m) {
    if (frame.image_width == 0 || frame.image_height == 0) return false;
    const auto* left = find_joint(frame, kCocoLeftShoulder, config.min_joint_score);
    const auto* right = find_joint(frame, kCocoRightShoulder, config.min_joint_score);
    const auto* wrist = find_joint(frame, right_handed ? kCocoRightWrist : kCocoLeftWrist,
                                   config.min_joint_score);
    if (left == nullptr || right == nullptr || wrist == nullptr) return false;

    // Pixel units keep the aspect ratio; image y points down.
    const auto w = static_cast<float>(frame.image_width);
    const auto h = static_cast<float>(frame.image_height);
    const float lx = left->x_normalized * w, ly = left->y_normalized * h;
    const float rx = right->x_normalized * w, ry = right->y_normalized * h;
    const float shoulder_px = std::hypot(rx - lx, ry - ly);
    if (shoulder_px < 5.0f) return false;

    // u: toward the player's right shoulder (anatomical, so mirroring does not
    // matter); v: perpendicular to u, pointing up in the image.
    const float ux = (rx - lx) / shoulder_px, uy = (ry - ly) / shoulder_px;
    float vx = uy, vy = -ux;
    if (vy > 0.0f) {
        vx = -vx;
        vy = -vy;
    }
    const float dx = wrist->x_normalized * w - 0.5f * (lx + rx);
    const float dy = wrist->y_normalized * h - 0.5f * (ly + ry);
    const float metres_per_px = config.shoulder_width_m / shoulder_px;
    position_m = {(dx * ux + dy * uy) * metres_per_px, (dx * vx + dy * vy) * metres_per_px,
                  -config.grip_forward_m};
    return std::isfinite(position_m.x) && std::isfinite(position_m.y);
}

bool ServeDetector::update(const OrientationFilter& filter, std::uint64_t now_pi_us,
                           const FusionConfig& config) {
    bool raised = false;
    if (filter.valid()) {
        const Vec3 axis = rotate(filter.orientation(), config.racket_axis_sensor);
        const float n = length(axis);
        if (n > 0.0f) {
            const float elevation = std::asin(std::clamp(axis.y / n, -1.0f, 1.0f));
            raised = elevation >= config.serve_raise_deg * std::numbers::pi_v<float> / 180.0f;
        }
    }
    if (!raised) {
        raised_ = false;
        return false;
    }
    if (!raised_) {
        raised_ = true;
        raised_since_us_ = now_pi_us;
    }
    return now_pi_us - raised_since_us_ >= config.serve_hold_us;
}

}  // namespace motion_tennis::physics::successor
