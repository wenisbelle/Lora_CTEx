// link_master.hpp - the Pi side of the release protocol, without any I/O.
//
// The Pi is the master: it sends one request at a time (a release command or a
// heartbeat PING) and waits for the receiver's answer or a timeout before sending the
// next one. From the answers (and the missing ones) it works out the link state.
//
// The caller owns the serial port and the clock:
//   - next_tx(now)      -> byte to write now, if any
//   - on_rx(byte, now)  -> every byte read from the serial port
//   - tick(now)         -> regularly, to detect timeouts
//   - take_events()     -> what happened, for the UI / log
//
// A release command is sent once and never repeated automatically: if its answer is
// lost, a repeat would turn the servo another 45 degrees. The next heartbeat answer
// shows the real servo position instead.

#pragma once

#include <cstdint>
#include <optional>
#include <vector>

#include "release_protocol.h"

enum class LinkState {
    Waiting,   // no answer yet since start
    Ok,        // last request answered
    Unstable,  // 1 or more of the last requests unanswered, but fewer than lost_after
    Lost,      // lost_after requests in a row unanswered
};

const char* link_state_name(LinkState s);

struct LinkEvent {
    enum class Kind {
        StateChanged,     // state = the new state
        HeartbeatOk,      // PING answered: rtt_ms, position
        HeartbeatMissed,  // PING not answered in time
        CommandSent,      // command written to the radio
        CommandDone,      // command answered, servo moved: position, rtt_ms
        CommandAtLimit,   // command answered, servo was already at its end: position, rtt_ms
        CommandNoAck,     // command not answered in time (it may or may not have run)
        LateReply,        // an answer that matches no waiting request (e.g. after its timeout)
    };
    Kind      kind;
    int64_t   time_ms  = 0;
    uint8_t   command  = 0;   // RP_CMD_* this event is about
    uint8_t   code     = 0;   // reply code (CommandDone/AtLimit/HeartbeatOk/LateReply)
    int       position = -1;  // servo position in the answer, -1 if none
    int64_t   rtt_ms   = -1;
    LinkState state    = LinkState::Waiting;
};

class LinkMaster {
public:
    struct Config {
        int64_t heartbeat_period_ms = 2000;  // a PING this often (start to start)
        int64_t reply_timeout_ms    = 1500;  // a request is unanswered after this long
        int64_t turnaround_ms       = 50;    // pause after an answer before the next request
        int     lost_after          = 3;     // unanswered requests in a row -> Lost
    };

    explicit LinkMaster(const Config& cfg);
    LinkMaster() : LinkMaster(Config{}) {}

    // Queues a release command (RP_CMD_RELEASE_LEFT / RIGHT). It goes out as soon as
    // the request in flight (if any) is answered or times out. Returns false if
    // another command is still queued or waiting for its answer, or if cmd is invalid.
    bool request(uint8_t cmd);

    // The byte to write now, or nothing. Marks it as sent at now_ms.
    std::optional<uint8_t> next_tx(int64_t now_ms);

    void on_rx(uint8_t byte, int64_t now_ms);
    void tick(int64_t now_ms);

    std::vector<LinkEvent> take_events();

    // ---- status
    LinkState          state() const { return state_; }
    std::optional<int> position() const { return position_; }
    bool               command_busy() const { return pending_command() != 0; }
    // The release command that is queued or waiting for its answer, 0 = none.
    uint8_t            pending_command() const {
        if (queued_ != 0) return queued_;
        return (in_flight_ && in_flight_->cmd != RP_CMD_PING) ? in_flight_->cmd : 0;
    }
    // True while the pending command has been sent and its answer is awaited.
    bool               command_in_flight() const { return in_flight_ && in_flight_->cmd != RP_CMD_PING; }
    int                consecutive_misses() const { return misses_in_row_; }
    int64_t            last_reply_ms() const { return last_reply_ms_; }   // -1 = never
    int64_t            last_rtt_ms() const { return last_rtt_ms_; }       // -1 = none yet
    uint32_t           requests_sent() const { return requests_sent_; }
    uint32_t           requests_answered() const { return requests_answered_; }
    const Config&      config() const { return cfg_; }

private:
    struct InFlight {
        uint8_t cmd;
        int64_t sent_ms;
    };

    void emit(LinkEvent ev) { events_.push_back(ev); }
    void update_state(int64_t now_ms);
    void handle_reply(uint8_t code, int position, int64_t now_ms);

    Config                  cfg_;
    rp_parser_t             parser_{};
    std::optional<InFlight> in_flight_;
    uint8_t                 queued_ = 0;         // release command waiting to go out
    int64_t                 last_tx_ms_ = -1;    // when the last request went out
    int64_t                 last_reply_ms_ = -1;
    int64_t                 last_rtt_ms_ = -1;
    int                     misses_in_row_ = 0;
    bool                    ever_answered_ = false;
    LinkState               state_ = LinkState::Waiting;
    std::optional<int>      position_;
    uint32_t                requests_sent_ = 0;
    uint32_t                requests_answered_ = 0;
    std::vector<LinkEvent>  events_;
};
