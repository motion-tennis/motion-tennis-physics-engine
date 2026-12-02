#include "motion_tennis/physics/wire_codec.hpp"

#include <bit>
#include <cstring>

namespace motion_tennis::physics::wire {
namespace {

using successor::InputDisposition;
using successor::InputQuality;
using successor::ServeDisposition;

enum WireType : std::uint32_t { kVarint = 0, kFixed64 = 1, kLength = 2, kFixed32 = 5 };

// Reads one varint of at most ten bytes / 64 bits; false if truncated or longer.
bool read_varint(const std::uint8_t*& at, const std::uint8_t* end, std::uint64_t& value) {
    value = 0;
    for (int shift = 0; shift < 64; shift += 7) {
        if (at == end) return false;
        const std::uint8_t byte = *at++;
        if (shift == 63 && byte > 1) return false;
        value |= std::uint64_t{byte & 0x7fu} << shift;
        if ((byte & 0x80) == 0) return true;
    }
    return false;
}

// ---- Encoding ----

class Writer {
public:
    Writer(std::uint8_t* data, std::size_t capacity) : data_(data), capacity_(capacity) {}

    void varint(std::uint32_t field, std::uint64_t value) {
        if (value == 0) return;  // Proto3 omits zero values.
        tag(field, kVarint);
        raw_varint(value);
    }
    void boolean(std::uint32_t field, bool value) { varint(field, value ? 1 : 0); }
    void real(std::uint32_t field, float value) {
        const auto bits = std::bit_cast<std::uint32_t>(value);
        if (bits == 0) return;  // Bitwise zero like the official encoders; -0.0 is kept.
        tag(field, kFixed32);
        for (int i = 0; i < 4; ++i) put(static_cast<std::uint8_t>(bits >> (8 * i)));
    }
    void bytes(std::uint32_t field, const std::uint8_t* value, std::size_t size) {
        if (size == 0) return;
        length_prefixed(field, value, size);
    }
    void text(std::uint32_t field, const char* value) {
        if (value != nullptr) bytes(field, reinterpret_cast<const std::uint8_t*>(value),
                                    std::strlen(value));
    }
    // A present submessage is always written, even when empty.
    template <typename Body> void message(std::uint32_t field, Body&& body) {
        Buffer scratch;
        Writer inner(scratch.data(), scratch.size());
        body(inner);
        if (!inner.ok()) {
            ok_ = false;
            return;
        }
        length_prefixed(field, scratch.data(), inner.size());
    }
    // Field-less varint, for packed repeated fields.
    void raw_varint(std::uint64_t value) {
        while (value >= 0x80) {
            put(static_cast<std::uint8_t>(value | 0x80));
            value >>= 7;
        }
        put(static_cast<std::uint8_t>(value));
    }
    void vec3(std::uint32_t field, const Vec3& v) {
        message(field, [&](Writer& w) {
            w.real(1, v.x);
            w.real(2, v.y);
            w.real(3, v.z);
        });
    }
    void quat(std::uint32_t field, const Quat& q) {
        message(field, [&](Writer& w) {
            w.real(1, q.x);
            w.real(2, q.y);
            w.real(3, q.z);
            w.real(4, q.w);
        });
    }

    bool ok() const { return ok_; }
    std::size_t size() const { return size_; }

private:
    void tag(std::uint32_t field, std::uint32_t type) {
        raw_varint((std::uint64_t{field} << 3) | type);
    }
    void length_prefixed(std::uint32_t field, const std::uint8_t* value, std::size_t size) {
        tag(field, kLength);
        raw_varint(size);
        if (size > capacity_ - size_ || !ok_) {
            ok_ = false;
            return;
        }
        std::memcpy(data_ + size_, value, size);
        size_ += size;
    }
    void put(std::uint8_t byte) {
        if (size_ == capacity_) {
            ok_ = false;
            return;
        }
        data_[size_++] = byte;
    }

    std::uint8_t* data_;
    std::size_t capacity_;
    std::size_t size_ = 0;
    bool ok_ = true;
};

std::size_t finish(const Writer& writer) { return writer.ok() ? writer.size() : 0; }

// ---- Decoding ----

struct Field {
    std::uint32_t number = 0;
    std::uint32_t type = 0;
    std::uint64_t value = 0;  // Varint value or fixed32 bits.
    const std::uint8_t* data = nullptr;
    std::size_t size = 0;
};

class Reader {
public:
    Reader(const std::uint8_t* data, std::size_t size) : at_(data), end_(data + size) {}

    // False at the end of the message or on malformed input (then failed()).
    bool next(Field& field) {
        if (at_ == end_ || failed_) return false;
        std::uint64_t key = 0;
        if (!read_varint(at_, end_, key) || (key >> 3) == 0 || (key >> 3) > 0x1fffffff) {
            return fail();
        }
        field = {};
        field.number = static_cast<std::uint32_t>(key >> 3);
        field.type = static_cast<std::uint32_t>(key & 7);
        switch (field.type) {
            case kVarint:
                if (!read_varint(at_, end_, field.value)) return fail();
                return true;
            case kFixed64:
                if (end_ - at_ < 8) return fail();
                at_ += 8;
                return true;
            case kFixed32:
                if (end_ - at_ < 4) return fail();
                for (int i = 0; i < 4; ++i) field.value |= std::uint64_t{at_[i]} << (8 * i);
                at_ += 4;
                return true;
            case kLength: {
                std::uint64_t length = 0;
                if (!read_varint(at_, end_, length) ||
                    length > static_cast<std::uint64_t>(end_ - at_)) {
                    return fail();
                }
                field.data = at_;
                field.size = static_cast<std::size_t>(length);
                at_ += length;
                return true;
            }
            default:
                return fail();  // Groups are not used by these schemas.
        }
    }
    bool failed() const { return failed_; }

private:
    bool fail() {
        failed_ = true;
        return false;
    }
    const std::uint8_t* at_;
    const std::uint8_t* end_;
    bool failed_ = false;
};

// Field accessors: a known field with an unexpected wire type is malformed.
// Narrowing follows Protobuf: uint32 keeps the low 32 bits.
bool get(const Field& f, std::uint64_t& out) {
    if (f.type != kVarint) return false;
    out = f.value;
    return true;
}
bool get(const Field& f, std::uint32_t& out) {
    if (f.type != kVarint) return false;
    out = static_cast<std::uint32_t>(f.value);
    return true;
}
bool get(const Field& f, bool& out) {
    if (f.type != kVarint) return false;
    out = f.value != 0;
    return true;
}
bool get(const Field& f, float& out) {
    if (f.type != kFixed32) return false;
    out = std::bit_cast<float>(static_cast<std::uint32_t>(f.value));
    return true;
}

// Each message decoder returns Ok, or the first error. Fields not listed are
// unknown and skipped.
template <typename Handler>
WireError parse(const std::uint8_t* data, std::size_t size, Handler&& handle) {
    Reader reader(data, size);
    Field field;
    while (reader.next(field)) {
        const WireError error = handle(field);
        if (error != WireError::Ok) return error;
    }
    return reader.failed() ? WireError::Malformed : WireError::Ok;
}

WireError check(bool ok) { return ok ? WireError::Ok : WireError::Malformed; }

WireError submessage_type(const Field& f) { return check(f.type == kLength); }

WireError decode_uuid(const Field& f, Uuid& out, bool& present) {
    if (f.type != kLength) return WireError::Malformed;
    if (f.size != kUuidSize) return WireError::BadUuid;
    std::memcpy(out.data(), f.data, kUuidSize);
    present = true;
    return WireError::Ok;
}

WireError decode_vec3(const Field& outer, Vec3& v) {
    if (outer.type != kLength) return WireError::Malformed;
    return parse(outer.data, outer.size, [&](const Field& f) {
        switch (f.number) {
            case 1: return check(get(f, v.x));
            case 2: return check(get(f, v.y));
            case 3: return check(get(f, v.z));
            default: return WireError::Ok;
        }
    });
}

WireError decode_quat(const Field& outer, Quat& q) {
    if (outer.type != kLength) return WireError::Malformed;
    q = Quat{0.0f, 0.0f, 0.0f, 0.0f};  // Absent components are zero on the wire.
    return parse(outer.data, outer.size, [&](const Field& f) {
        switch (f.number) {
            case 1: return check(get(f, q.x));
            case 2: return check(get(f, q.y));
            case 3: return check(get(f, q.z));
            case 4: return check(get(f, q.w));
            default: return WireError::Ok;
        }
    });
}

WireError decode_transaction(const Field& outer, Transaction& t, bool& has_session) {
    if (outer.type != kLength) return WireError::Malformed;
    return parse(outer.data, outer.size, [&](const Field& f) {
        switch (f.number) {
            case 1: return check(get(f, t.controller_id));
            case 2: return decode_uuid(f, t.session_id, has_session);
            case 3: return check(get(f, t.request_seq));
            default: return WireError::Ok;
        }
    });
}

WireError decode_controller_input(const Field& outer, ControllerInput& in) {
    if (outer.type != kLength) return WireError::Malformed;
    bool has_session = false;
    const auto error = parse(outer.data, outer.size, [&](const Field& f) {
        switch (f.number) {
            case 1:
                in.has_transaction = true;
                return decode_transaction(f, in.transaction, has_session);
            case 2: return check(get(f, in.t0_us));
            case 3: return check(get(f, in.sample_id));
            case 4:
                if (f.type != kLength) return WireError::Malformed;
                return parse(f.data, f.size, [&](const Field& s) {
                    switch (s.number) {
                        case 1: return check(get(s, in.capture_us));
                        case 5: return check(get(s, in.capture_timing_valid));
                        default: return WireError::Ok;
                    }
                });
            case 6: return check(get(f, in.association_version));
            case 7: return check(get(f, in.calibration_id));
            case 8: return decode_vec3(f, in.specific_force_m_s2);
            case 9: return decode_vec3(f, in.angular_velocity_rad_s);
            case 10: return check(get(f, in.sensor_saturated));
            case 11: return check(get(f, in.battery_millivolts));
            default: return WireError::Ok;
        }
    });
    if (error != WireError::Ok) return error;
    // Without a full transaction no reply can be addressed.
    if (!in.has_transaction || !has_session) return WireError::MissingField;
    return WireError::Ok;
}

WireError decode_skeleton(const Field& outer, SkeletonFrame& frame) {
    if (outer.type != kLength) return WireError::Malformed;
    return parse(outer.data, outer.size, [&](const Field& f) {
        switch (f.number) {
            case 1: return check(get(f, frame.frame_id));
            case 2: return check(get(f, frame.person_id));
            case 3:
                if (f.type != kLength) return WireError::Malformed;
                return parse(f.data, f.size, [&](const Field& s) {
                    return s.number == 1 ? check(get(s, frame.capture_us)) : WireError::Ok;
                });
            case 6: return check(get(f, frame.image_width));
            case 7: return check(get(f, frame.image_height));
            case 8: return check(get(f, frame.calibration_id));
            case 9: return check(get(f, frame.state));
            case 10: {
                if (f.type != kLength) return WireError::Malformed;
                Joint2D joint;
                const auto error = parse(f.data, f.size, [&](const Field& j) {
                    switch (j.number) {
                        case 1: return check(get(j, joint.coco_joint_index));
                        case 2: return check(get(j, joint.x_normalized));
                        case 3: return check(get(j, joint.y_normalized));
                        case 4: return check(get(j, joint.score));
                        case 5: return check(get(j, joint.state));
                        default: return WireError::Ok;
                    }
                });
                if (error != WireError::Ok) return error;
                return frame.joints.push_back(joint) ? WireError::Ok : WireError::TooManyItems;
            }
            default: return WireError::Ok;
        }
    });
}

WireError decode_frame_status(const Field& outer, FrameStatus& status) {
    if (outer.type != kLength) return WireError::Malformed;
    return parse(outer.data, outer.size, [&](const Field& f) {
        switch (f.number) {
            case 1: return check(get(f, status.frame_id));
            case 2: {
                if (f.type == kVarint) {
                    return status.person_ids.push_back(static_cast<std::uint32_t>(f.value))
                               ? WireError::Ok
                               : WireError::TooManyItems;
                }
                if (f.type != kLength) return WireError::Malformed;
                // Packed encoding (proto3 default): consecutive varints.
                const std::uint8_t* at = f.data;
                const std::uint8_t* end = f.data + f.size;
                while (at < end) {
                    std::uint64_t value = 0;
                    if (!read_varint(at, end, value)) return WireError::Malformed;
                    if (!status.person_ids.push_back(static_cast<std::uint32_t>(value))) {
                        return WireError::TooManyItems;
                    }
                }
                return WireError::Ok;
            }
            case 3: return check(get(f, status.frames_dropped_total));
            case 4: return check(get(f, status.camera_ready));
            default: return WireError::Ok;
        }
    });
}

WireError decode_feedback(const Field& outer, FeedbackResult& fb) {
    if (outer.type != kLength) return WireError::Malformed;
    bool has_session = false;
    return parse(outer.data, outer.size, [&](const Field& f) {
        std::uint32_t value = 0;
        switch (f.number) {
            case 1: return decode_transaction(f, fb.transaction, has_session);
            case 2:
                if (!get(f, value)) return WireError::Malformed;
                if (value > static_cast<std::uint32_t>(Outcome::InternalError)) {
                    return WireError::BadEnum;
                }
                fb.outcome = static_cast<Outcome>(value);
                return WireError::Ok;
            case 3: return check(get(f, fb.committed));
            case 9: return check(get(f, fb.simulation_tick));
            case 10:
                if (f.type != kLength) return WireError::Malformed;
                fb.has_cue = true;
                return parse(f.data, f.size, [&](const Field& c) {
                    std::uint32_t kind = 0;
                    switch (c.number) {
                        case 1:
                            if (!get(c, kind)) return WireError::Malformed;
                            if (kind > static_cast<std::uint32_t>(CueKind::Fault)) {
                                return WireError::BadEnum;
                            }
                            fb.cue.kind = static_cast<CueKind>(kind);
                            return WireError::Ok;
                        case 2: return check(get(c, fb.cue.cue_id));
                        case 3: return check(get(c, fb.cue.intensity));
                        case 4: return check(get(c, fb.cue.duration_ms));
                        case 5: return check(get(c, fb.cue.electrical_eligible));
                        default: return WireError::Ok;
                    }
                });
            default: return WireError::Ok;
        }
    });
}

void encode_transaction(Writer& w, std::uint32_t field, const Transaction& t) {
    w.message(field, [&](Writer& m) {
        m.varint(1, t.controller_id);
        m.bytes(2, t.session_id.data(), t.session_id.size());
        m.varint(3, t.request_seq);
    });
}

// ---- motion.v04 helpers ----

void encode_identity(Writer& w, std::uint32_t field, const successor::InputIdentity& id) {
    w.message(field, [&](Writer& m) {
        m.varint(1, id.run_id);
        m.varint(2, id.pi_session_id);
        m.varint(3, id.controller_id);
        m.varint(4, id.controller_boot_session);
        m.varint(5, id.request_sequence);
        m.varint(6, id.sample_id);
        m.varint(7, id.player_slot);
        m.varint(8, id.association_version);
        m.varint(9, id.calibration_id);
    });
}

WireError decode_identity(const Field& outer, successor::InputIdentity& id) {
    if (outer.type != kLength) return WireError::Malformed;
    return parse(outer.data, outer.size, [&](const Field& f) {
        switch (f.number) {
            case 1: return check(get(f, id.run_id));
            case 2: return check(get(f, id.pi_session_id));
            case 3: return check(get(f, id.controller_id));
            case 4: return check(get(f, id.controller_boot_session));
            case 5: return check(get(f, id.request_sequence));
            case 6: return check(get(f, id.sample_id));
            case 7: return check(get(f, id.player_slot));
            case 8: return check(get(f, id.association_version));
            case 9: return check(get(f, id.calibration_id));
            default: return WireError::Ok;
        }
    });
}

WireError decode_racket_input(const Field& outer, successor::RacketInput& in) {
    if (outer.type != kLength) return WireError::Malformed;
    return parse(outer.data, outer.size, [&](const Field& f) {
        std::uint32_t quality = 0;
        switch (f.number) {
            case 1: return decode_identity(f, in.identity);
            case 2: return check(get(f, in.timing.imu_source_time_us));
            case 3: return check(get(f, in.timing.capture_pi_us));
            case 4: return check(get(f, in.timing.fusion_pi_us));
            case 5: return check(get(f, in.timing.camera_frame_id));
            case 6: return check(get(f, in.timing.camera_person_id));
            case 7: return decode_vec3(f, in.pose.grip_position_m);
            case 8: return check(get(f, in.pose.position_valid));
            case 9: return check(get(f, in.pose.depth_measured));
            case 10: return decode_quat(f, in.pose.orientation);
            case 11: return check(get(f, in.pose.orientation_valid));
            case 12: return decode_vec3(f, in.motion.angular_velocity_rad_s);
            case 13: return decode_vec3(f, in.motion.linear_velocity_m_s);
            case 14: return check(get(f, in.motion.linear_velocity_valid));
            case 15:
                if (!get(f, quality)) return WireError::Malformed;
                if (quality > static_cast<std::uint32_t>(InputQuality::SensorSaturated)) {
                    return WireError::BadEnum;
                }
                in.quality = static_cast<InputQuality>(quality);
                return WireError::Ok;
            case 16: return check(get(f, in.serve.candidate));
            case 17: return check(get(f, in.serve.gesture_id));
            case 18: return check(get(f, in.serve.onset_pi_us));
            default: return WireError::Ok;
        }
    });
}

// Wire Disposition 1..5 maps to InputDisposition AppliedNoContact..TechnicalFailure.
WireError decode_input_result(const Field& outer, successor::InputResult& r) {
    if (outer.type != kLength) return WireError::Malformed;
    bool has_disposition = false;
    const auto error = parse(outer.data, outer.size, [&](const Field& f) {
        std::uint32_t value = 0;
        successor::InputIdentity id;
        switch (f.number) {
            case 1: {
                const auto e = decode_identity(f, id);
                r.run_id = id.run_id;
                r.pi_session_id = id.pi_session_id;
                r.controller_id = id.controller_id;
                r.controller_boot_session = id.controller_boot_session;
                r.request_sequence = id.request_sequence;
                r.sample_id = id.sample_id;
                r.player_slot = id.player_slot;
                r.association_version = id.association_version;
                return e;
            }
            case 2: return check(get(f, r.gesture_id));
            case 3: return check(get(f, r.unity_session_id));
            case 4: return check(get(f, r.unity_tick));
            case 5:
                if (!get(f, value)) return WireError::Malformed;
                if (value == 0 || value > static_cast<std::uint32_t>(InputDisposition::Count)) {
                    return WireError::BadEnum;
                }
                r.disposition = static_cast<InputDisposition>(value - 1);
                has_disposition = true;
                return WireError::Ok;
            case 6: return check(get(f, r.contact_id));
            case 7: return check(get(f, r.contact_tick));
            case 8:
                if (!get(f, value)) return WireError::Malformed;
                if (value >= static_cast<std::uint32_t>(ServeDisposition::Count)) {
                    return WireError::BadEnum;
                }
                r.serve = static_cast<ServeDisposition>(value);
                return WireError::Ok;
            case 9: return check(get(f, r.feedback_eligible));
            default: return WireError::Ok;
        }
    });
    if (error != WireError::Ok) return error;
    return has_disposition ? WireError::Ok : WireError::BadEnum;  // Absent means unspecified.
}

WireError decode_pi_status(const Field& outer, PiStatus& s) {
    if (outer.type != kLength) return WireError::Malformed;
    return parse(outer.data, outer.size, [&](const Field& f) {
        switch (f.number) {
            case 1: return check(get(f, s.pi_session_id));
            case 2: return check(get(f, s.pi_time_us));
            case 3: return check(get(f, s.camera_connected));
            case 4: return check(get(f, s.camera_last_frame_age_ms));
            case 5: {
                if (f.type != kLength) return WireError::Malformed;
                ControllerStatus c;
                const auto e = parse(f.data, f.size, [&](const Field& g) {
                    switch (g.number) {
                        case 1: return check(get(g, c.controller_id));
                        case 2: return check(get(g, c.player_slot));
                        case 3: return check(get(g, c.connected));
                        case 4: return check(get(g, c.last_sample_age_ms));
                        case 5: return check(get(g, c.samples_per_s));
                        default: return WireError::Ok;
                    }
                });
                if (e != WireError::Ok) return e;
                return s.controllers.push_back(c) ? WireError::Ok : WireError::TooManyItems;
            }
            case 6: return check(get(f, s.inputs_sent));
            case 7: return check(get(f, s.results_accepted));
            case 8: return check(get(f, s.timeouts));
            case 9: return check(get(f, s.feedback_routed));
            case 10: return check(get(f, s.inputs_rejected));
            case 11: return check(get(f, s.results_rejected));
            case 12: return check(get(f, s.replies_sent));
            default: return WireError::Ok;
        }
    });
}

}  // namespace

const char* to_string(WireError error) {
    switch (error) {
        case WireError::Ok: return "ok";
        case WireError::TooLarge: return "too_large";
        case WireError::Malformed: return "malformed";
        case WireError::WrongVersion: return "wrong_version";
        case WireError::MissingBody: return "missing_body";
        case WireError::UnexpectedBody: return "unexpected_body";
        case WireError::MissingField: return "missing_field";
        case WireError::BadUuid: return "bad_uuid";
        case WireError::TooManyItems: return "too_many_items";
        case WireError::BadEnum: return "bad_enum";
        case WireError::Count: break;
    }
    return "unknown";
}

WireError decode_v03(const std::uint8_t* data, std::size_t size, V03Envelope& out) {
    out = V03Envelope{};
    out.minor = 0;
    if (size > kMaxDatagram) return WireError::TooLarge;
    // The body is decoded after the version check, so foreign versions are
    // reported as WrongVersion rather than as a body error.
    Field body;
    bool unexpected = false;
    const auto error = parse(data, size, [&](const Field& f) {
        switch (f.number) {
            case 1: return check(get(f, out.major));
            case 2: return check(get(f, out.minor));
            case 3: return check(get(f, out.sender_id));
            case 4: return decode_uuid(f, out.sender_session_id, out.has_sender_session);
            case 5: return check(get(f, out.message_seq));
            case 6: return check(get(f, out.sent_time_us));
            case 7: return check(get(f, out.clock_id));
            case 8: return decode_uuid(f, out.run_id, out.has_run_id);
            case 20: case 21: case 22: case 27:
                body = f;  // Oneof: the last member wins.
                unexpected = false;
                return submessage_type(f);
            default:
                // Other oneof members of motion.v03 are not for the Pi node.
                if ((f.number >= 23 && f.number <= 28) || (f.number >= 40 && f.number <= 45)) {
                    unexpected = true;
                    body = {};
                    return submessage_type(f);
                }
                return WireError::Ok;
        }
    });
    if (error != WireError::Ok) return error;
    if (out.major != 0 || out.minor != 3) return WireError::WrongVersion;
    if (unexpected) return WireError::UnexpectedBody;
    switch (body.number) {
        case 20:
            out.body = V03Body::ControllerInput;
            return decode_controller_input(body, out.controller_input);
        case 21:
            out.body = V03Body::SkeletonFrame;
            return decode_skeleton(body, out.skeleton_frame);
        case 22:
            out.body = V03Body::FrameStatus;
            return decode_frame_status(body, out.frame_status);
        case 27:
            out.body = V03Body::FeedbackResult;
            return decode_feedback(body, out.feedback_result);
        default: return WireError::MissingBody;
    }
}

std::size_t encode_v03(const V03Envelope& e, Buffer& out) {
    Writer w(out.data(), out.size());
    w.varint(1, e.major);
    w.varint(2, e.minor);
    w.varint(3, e.sender_id);
    if (e.has_sender_session) w.bytes(4, e.sender_session_id.data(), kUuidSize);
    w.varint(5, e.message_seq);
    w.varint(6, e.sent_time_us);
    w.varint(7, e.clock_id);
    if (e.has_run_id) w.bytes(8, e.run_id.data(), kUuidSize);
    switch (e.body) {
        case V03Body::ControllerInput: {
            const auto& in = e.controller_input;
            w.message(20, [&](Writer& m) {
                encode_transaction(m, 1, in.transaction);
                m.varint(2, in.t0_us);
                m.varint(3, in.sample_id);
                m.message(4, [&](Writer& s) {
                    s.varint(1, in.capture_us);
                    s.boolean(5, in.capture_timing_valid);
                });
                m.varint(6, in.association_version);
                m.varint(7, in.calibration_id);
                m.vec3(8, in.specific_force_m_s2);
                m.vec3(9, in.angular_velocity_rad_s);
                m.boolean(10, in.sensor_saturated);
                m.varint(11, in.battery_millivolts);
            });
            break;
        }
        case V03Body::SkeletonFrame: {
            const auto& frame = e.skeleton_frame;
            w.message(21, [&](Writer& m) {
                m.varint(1, frame.frame_id);
                m.varint(2, frame.person_id);
                m.message(3, [&](Writer& s) { s.varint(1, frame.capture_us); });
                m.varint(6, frame.image_width);
                m.varint(7, frame.image_height);
                m.varint(8, frame.calibration_id);
                m.varint(9, frame.state);
                for (const auto& joint : frame.joints) {
                    m.message(10, [&](Writer& j) {
                        j.varint(1, joint.coco_joint_index);
                        j.real(2, joint.x_normalized);
                        j.real(3, joint.y_normalized);
                        j.real(4, joint.score);
                        j.varint(5, joint.state);
                    });
                }
            });
            break;
        }
        case V03Body::FrameStatus: {
            const auto& status = e.frame_status;
            w.message(22, [&](Writer& m) {
                m.varint(1, status.frame_id);
                if (!status.person_ids.empty()) {
                    m.message(2, [&](Writer& packed) {
                        for (const auto id : status.person_ids) packed.raw_varint(id);
                    });
                }
                m.varint(3, status.frames_dropped_total);
                m.boolean(4, status.camera_ready);
            });
            break;
        }
        case V03Body::FeedbackResult: {
            const auto& fb = e.feedback_result;
            w.message(27, [&](Writer& m) {
                encode_transaction(m, 1, fb.transaction);
                m.varint(2, static_cast<std::uint32_t>(fb.outcome));
                m.boolean(3, fb.committed);
                m.varint(9, fb.simulation_tick);
                if (fb.has_cue) {
                    m.message(10, [&](Writer& c) {
                        c.varint(1, static_cast<std::uint32_t>(fb.cue.kind));
                        c.varint(2, fb.cue.cue_id);
                        c.real(3, fb.cue.intensity);
                        c.varint(4, fb.cue.duration_ms);
                        c.boolean(5, fb.cue.electrical_eligible);
                    });
                }
                m.text(11, fb.reason);
            });
            break;
        }
        case V03Body::None: return 0;
    }
    return finish(w);
}

WireError decode_v04(const std::uint8_t* data, std::size_t size, V04Envelope& out) {
    out = V04Envelope{};
    out.minor = 0;
    if (size > kMaxDatagram) return WireError::TooLarge;
    Field body;
    const auto error = parse(data, size, [&](const Field& f) {
        switch (f.number) {
            case 1: return check(get(f, out.major));
            case 2: return check(get(f, out.minor));
            case 3: return check(get(f, out.sender_session_id));
            case 4: return check(get(f, out.message_seq));
            case 10: case 11: case 12:
                body = f;  // Oneof: the last member wins.
                return submessage_type(f);
            default: return WireError::Ok;
        }
    });
    if (error != WireError::Ok) return error;
    if (out.major != 0 || out.minor != 4) return WireError::WrongVersion;
    switch (body.number) {
        case 10:
            out.body = V04Body::RacketInput;
            return decode_racket_input(body, out.racket_input);
        case 11:
            out.body = V04Body::InputResult;
            return decode_input_result(body, out.input_result);
        case 12:
            out.body = V04Body::PiStatus;
            return decode_pi_status(body, out.pi_status);
        default: return WireError::MissingBody;
    }
}

std::size_t encode_v04(const V04Envelope& e, Buffer& out) {
    Writer w(out.data(), out.size());
    w.varint(1, e.major);
    w.varint(2, e.minor);
    w.varint(3, e.sender_session_id);
    w.varint(4, e.message_seq);
    switch (e.body) {
        case V04Body::RacketInput: {
            const auto& in = e.racket_input;
            w.message(10, [&](Writer& m) {
                encode_identity(m, 1, in.identity);
                m.varint(2, in.timing.imu_source_time_us);
                m.varint(3, in.timing.capture_pi_us);
                m.varint(4, in.timing.fusion_pi_us);
                m.varint(5, in.timing.camera_frame_id);
                m.varint(6, in.timing.camera_person_id);
                m.vec3(7, in.pose.grip_position_m);
                m.boolean(8, in.pose.position_valid);
                m.boolean(9, in.pose.depth_measured);
                m.quat(10, in.pose.orientation);
                m.boolean(11, in.pose.orientation_valid);
                m.vec3(12, in.motion.angular_velocity_rad_s);
                m.vec3(13, in.motion.linear_velocity_m_s);
                m.boolean(14, in.motion.linear_velocity_valid);
                m.varint(15, static_cast<std::uint32_t>(in.quality));
                m.boolean(16, in.serve.candidate);
                m.varint(17, in.serve.gesture_id);
                m.varint(18, in.serve.onset_pi_us);
            });
            break;
        }
        case V04Body::InputResult: {
            const auto& r = e.input_result;
            if (r.disposition >= InputDisposition::Count) return 0;
            w.message(11, [&](Writer& m) {
                successor::InputIdentity id;
                id.run_id = r.run_id;
                id.pi_session_id = r.pi_session_id;
                id.controller_id = r.controller_id;
                id.controller_boot_session = r.controller_boot_session;
                id.request_sequence = r.request_sequence;
                id.sample_id = r.sample_id;
                id.player_slot = r.player_slot;
                id.association_version = r.association_version;
                encode_identity(m, 1, id);
                m.varint(2, r.gesture_id);
                m.varint(3, r.unity_session_id);
                m.varint(4, r.unity_tick);
                m.varint(5, static_cast<std::uint32_t>(r.disposition) + 1);
                m.varint(6, r.contact_id);
                m.varint(7, r.contact_tick);
                m.varint(8, static_cast<std::uint32_t>(r.serve));
                m.boolean(9, r.feedback_eligible);
            });
            break;
        }
        case V04Body::PiStatus: {
            const auto& s = e.pi_status;
            w.message(12, [&](Writer& m) {
                m.varint(1, s.pi_session_id);
                m.varint(2, s.pi_time_us);
                m.boolean(3, s.camera_connected);
                m.varint(4, s.camera_last_frame_age_ms);
                for (const auto& c : s.controllers) {
                    m.message(5, [&](Writer& g) {
                        g.varint(1, c.controller_id);
                        g.varint(2, c.player_slot);
                        g.boolean(3, c.connected);
                        g.varint(4, c.last_sample_age_ms);
                        g.real(5, c.samples_per_s);
                    });
                }
                m.varint(6, s.inputs_sent);
                m.varint(7, s.results_accepted);
                m.varint(8, s.timeouts);
                m.varint(9, s.feedback_routed);
                m.varint(10, s.inputs_rejected);
                m.varint(11, s.results_rejected);
                m.varint(12, s.replies_sent);
            });
            break;
        }
        case V04Body::None: return 0;
    }
    return finish(w);
}

}  // namespace motion_tennis::physics::wire
