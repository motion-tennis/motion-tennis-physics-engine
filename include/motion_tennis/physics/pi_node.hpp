#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <string>

#include <netinet/in.h>

#include "motion_tennis/physics/bounded_vector.hpp"
#include "motion_tennis/physics/fusion.hpp"
#include "motion_tennis/physics/racket_input.hpp"
#include "motion_tennis/physics/wire_codec.hpp"

// Raspberry Pi node runtime (Linux, one poll() loop, no threads).
//
// Per controller sample: decode motion.v03 controller_input -> fuse -> send one
// motion.v04 racket_input to Unity immediately -> route Unity's input_result
// through ResultRouter -> send exactly one motion.v03 feedback_result back to
// the sample's source endpoint. Samples that cannot be sent (local rejection)
// and inputs without a timely result are also answered once, with a failure
// outcome. Only undecodable datagrams (no transaction to address) get no reply;
// they are counted.
namespace motion_tennis::physics::successor {

struct ControllerConfig {
    std::uint32_t controller_id = 0;
    std::uint32_t player_slot = 0;
    std::uint32_t person_id = 0;  // Camera person; 0 = no camera position.
    bool right_handed = true;
};

struct NodeConfig {
    std::string bind_host = "0.0.0.0";
    std::uint16_t controller_port = 41000;  // 0 = ephemeral (tests).
    std::uint16_t camera_port = 41020;
    std::uint16_t unity_listen_port = 41051;
    std::string unity_host = "127.0.0.1";
    std::uint16_t unity_port = 41050;
    BoundedVector<ControllerConfig, kMaxControllers> controllers;
    std::uint64_t run_id = 1;
    std::uint32_t association_version = 1;
    std::uint32_t calibration_id = 1;
    std::uint32_t feedback_sender_id = 100;  // v0.3 Envelope.sender_id of the Pi.
    RouterConfig router;
    FusionConfig fusion;
    std::uint64_t status_period_us = 100000;
    std::uint64_t connected_window_us = 500000;
    std::string journal_path;  // Empty = no journal.
    std::uint64_t journal_flush_us = 100000;
};

// v0.3 Outcome values, index of NodeCounters::replies.
inline constexpr std::size_t kOutcomeCount = 10;

struct NodeCounters {
    std::uint64_t controller_datagrams = 0;
    std::uint64_t controller_decode_errors = 0;
    std::uint64_t samples_answerable = 0;  // Distinct transaction keys that get one reply.
    std::uint64_t duplicate_inputs = 0;    // Repeated/older keys: no second reply.
    std::uint64_t ignored_after_stop = 0;
    std::uint64_t unconfigured_controller = 0;
    std::uint64_t stale_session_samples = 0;
    std::uint64_t controller_restarts = 0;
    std::uint64_t camera_datagrams = 0;
    std::uint64_t camera_decode_errors = 0;
    std::uint64_t skeleton_frames = 0;
    std::uint64_t grip_frames_valid = 0;
    std::uint64_t unity_datagrams = 0;
    std::uint64_t unity_decode_errors = 0;
    std::uint64_t unity_session_mismatch = 0;
    std::uint64_t unity_session_unverified = 0;  // New session without a matching input.
    std::uint64_t unity_restarts = 0;
    std::uint64_t unity_send_errors = 0;
    std::uint64_t inputs_with_position = 0;
    std::uint64_t serve_candidates = 0;
    std::uint64_t replies_sent = 0;
    std::uint64_t reply_send_errors = 0;
    std::array<std::uint64_t, kOutcomeCount> replies{};
    std::uint64_t cues_hit = 0;   // Eligible hit cues sent.
    std::uint64_t cues_miss = 0;  // Eligible miss cues sent.
    std::uint64_t late_cues_suppressed = 0;  // Cue cutoff passed before sending.
    std::uint64_t status_sent = 0;
    std::uint64_t journal_rows_lost = 0;
    std::uint64_t internal_errors = 0;
    std::array<std::uint64_t, static_cast<std::size_t>(wire::WireError::Count)> wire_errors{};
};

class PiNode {
public:
    explicit PiNode(NodeConfig config);
    ~PiNode();
    PiNode(const PiNode&) = delete;
    PiNode& operator=(const PiNode&) = delete;

    // Binds the three UDP sockets and opens the journal. False with a message.
    bool open(std::string& error);
    // Waits up to timeout_ms for datagrams, handles them and runs the timers.
    void poll_once(int timeout_ms);
    // Stops admitting samples and answers every open sample once (TIMEOUT,
    // no cue). Call before exiting.
    void stop();
    // Flushes the journal.
    void finish();

    std::uint16_t controller_port() const { return bound_controller_port_; }
    std::uint16_t camera_port() const { return bound_camera_port_; }
    std::uint16_t unity_listen_port() const { return bound_unity_port_; }
    std::uint64_t pi_session_id() const { return pi_session_id_; }
    const NodeCounters& counters() const { return counters_; }
    const ResultRouter& router() const { return router_; }
    std::size_t open_replies() const;
    std::uint64_t cue_id_base() const { return cue_id_base_; }
    std::string summary() const;

private:
    struct ReplySlot {
        bool used = false;
        std::uint64_t request_seq = 0;
        std::uint64_t boot_session = 0;
        wire::Uuid session{};
        bool has_run_id = false;
        wire::Uuid run_id{};
        sockaddr_in from{};
        std::uint64_t sample_id = 0;
        std::uint64_t pi_receive_us = 0;
        std::uint64_t unity_send_us = 0;
    };
    struct Grip {
        bool valid = false;
        Vec3 position_m;
        std::uint64_t frame_id = 0;
        std::uint64_t received_pi_us = 0;
    };
    struct Controller {
        ControllerConfig config;
        bool has_session = false;
        wire::Uuid session{};
        std::uint64_t boot_session = 0;
        std::uint64_t highest_request_seq = 0;  // Per boot session.
        std::array<wire::Uuid, 4> retired_sessions{};
        std::size_t retired_next = 0;
        std::uint64_t last_sample_pi_us = 0;
        std::uint64_t samples_this_second = 0;
        float samples_per_s = 0.0f;
        OrientationFilter filter;
        ServeDetector serve;
        Grip grip;
        std::array<ReplySlot, kPendingPerController> replies{};
    };
    // What the reply carries besides the outcome.
    struct ReplyDetail {
        wire::Cue cue;
        bool has_cue = false;
        std::uint64_t contact_id = 0;  // Unity contact, journal only.
        std::uint64_t unity_tick = 0;
        std::uint64_t result_receive_us = 0;
        const char* reason = nullptr;
    };

    struct UnconfiguredFence {
        std::uint32_t controller_id = 0;
        wire::Uuid session{};
        std::uint64_t highest_request_seq = 0;
    };

    static ReplyDetail because(const char* reason);
    std::uint64_t next_cue_id();
    bool admit_unconfigured(const wire::Transaction& tx);
    std::uint64_t now_us() const;
    void drain(int fd, int which);
    void on_controller_datagram(const std::uint8_t* data, std::size_t size,
                                const sockaddr_in& from, std::uint64_t now);
    void on_camera_datagram(const std::uint8_t* data, std::size_t size, std::uint64_t now);
    void on_unity_datagram(const std::uint8_t* data, std::size_t size, std::uint64_t now);
    void complete(const InputList& done, wire::Outcome outcome, const char* reason);
    void reply(const sockaddr_in& to, const wire::Transaction& tx, const wire::Uuid* run_id,
               wire::Outcome outcome, const ReplyDetail& detail, std::uint64_t sample_id,
               std::uint64_t pi_receive_us, std::uint64_t unity_send_us);
    void reply_slot(Controller& controller, ReplySlot& slot, wire::Outcome outcome,
                    const ReplyDetail& detail);
    void run_timers(std::uint64_t now);
    void send_status(std::uint64_t now);
    void journal_row(std::uint32_t controller_id, std::uint64_t request_seq,
                     std::uint64_t sample_id, std::uint64_t pi_receive_us,
                     std::uint64_t unity_send_us, std::uint64_t result_receive_us,
                     std::uint64_t reply_send_us, wire::Outcome outcome, const wire::Cue* cue,
                     std::uint64_t contact_id, const char* reason);
    void flush_journal();
    Controller* find_controller(std::uint32_t controller_id);
    ReplySlot* find_slot(Controller& controller, std::uint64_t boot, std::uint64_t request_seq);

    NodeConfig config_;
    std::uint64_t pi_session_id_ = 0;
    wire::Uuid pi_session_bytes_{};
    ResultRouter router_;
    ServeGestureTracker gestures_;
    BoundedVector<Controller, kMaxControllers> controllers_;
    int controller_fd_ = -1;
    int camera_fd_ = -1;
    int unity_fd_ = -1;
    std::uint16_t bound_controller_port_ = 0;
    std::uint16_t bound_camera_port_ = 0;
    std::uint16_t bound_unity_port_ = 0;
    sockaddr_in unity_addr_{};
    std::uint64_t unity_message_seq_ = 0;
    std::uint64_t feedback_message_seq_ = 0;
    std::array<std::uint64_t, 8> retired_unity_sessions_{};
    std::size_t retired_unity_next_ = 0;
    std::uint64_t cue_id_base_ = 0;
    std::uint64_t cue_seq_ = 0;
    std::array<UnconfiguredFence, 4> unconfigured_{};
    std::size_t unconfigured_next_ = 0;
    bool stopping_ = false;
    std::uint64_t last_camera_pi_us_ = 0;
    std::uint64_t next_status_us_ = 0;
    std::uint64_t next_rate_us_ = 0;
    std::uint64_t next_journal_flush_us_ = 0;
    std::FILE* journal_ = nullptr;
    std::string journal_buffer_;
    NodeCounters counters_;
};

// Parses "id:slot:person:hand" (hand R or L), e.g. "1:1:1:R".
bool parse_controller_config(const std::string& text, ControllerConfig& out);

}  // namespace motion_tennis::physics::successor
