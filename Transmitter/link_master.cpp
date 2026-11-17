// link_master.cpp - see link_master.hpp.

#include "link_master.hpp"

#include <utility>

const char* link_state_name(LinkState s) {
    switch (s) {
    case LinkState::Waiting:  return "WAITING";
    case LinkState::Ok:       return "OK";
    case LinkState::Unstable: return "UNSTABLE";
    case LinkState::Lost:     return "LOST";
    }
    return "?";
}

LinkMaster::LinkMaster(const Config& cfg) : cfg_(cfg) {
    rp_parser_reset(&parser_);
}

bool LinkMaster::request(uint8_t cmd) {
    if (cmd != RP_CMD_RELEASE_LEFT && cmd != RP_CMD_RELEASE_RIGHT) return false;
    if (command_busy()) return false;
    queued_ = cmd;
    return true;
}

std::optional<uint8_t> LinkMaster::next_tx(int64_t now_ms) {
    if (in_flight_) return std::nullopt;  // one request at a time
    if (last_reply_ms_ >= 0 && now_ms - last_reply_ms_ < cfg_.turnaround_ms) return std::nullopt;

    uint8_t cmd;
    if (queued_ != 0) {
        cmd = queued_;
        queued_ = 0;
    } else if (last_tx_ms_ < 0 || now_ms - last_tx_ms_ >= cfg_.heartbeat_period_ms) {
        cmd = RP_CMD_PING;
    } else {
        return std::nullopt;
    }

    in_flight_ = InFlight{cmd, now_ms};
    last_tx_ms_ = now_ms;
    requests_sent_++;
    if (cmd != RP_CMD_PING) emit(LinkEvent{LinkEvent::Kind::CommandSent, now_ms, cmd});
    return cmd;
}

void LinkMaster::on_rx(uint8_t byte, int64_t now_ms) {
    uint8_t code = 0, position = 0;
    if (rp_parser_feed(&parser_, byte, &code, &position)) handle_reply(code, position, now_ms);
}

void LinkMaster::handle_reply(uint8_t code, int position, int64_t now_ms) {
    // Any valid answer, even a late one, proves the receiver is alive and tells
    // where the servo is now.
    position_ = position;
    last_reply_ms_ = now_ms;
    ever_answered_ = true;
    misses_in_row_ = 0;

    const uint8_t cmd = rp_reply_command(code);
    if (in_flight_ && in_flight_->cmd == cmd) {
        const int64_t rtt = now_ms - in_flight_->sent_ms;
        in_flight_.reset();
        last_rtt_ms_ = rtt;
        requests_answered_++;

        LinkEvent::Kind kind = LinkEvent::Kind::CommandDone;
        if (cmd == RP_CMD_PING) {
            kind = LinkEvent::Kind::HeartbeatOk;
        } else if (code == RP_RSP_LEFT_LIMIT || code == RP_RSP_RIGHT_LIMIT) {
            kind = LinkEvent::Kind::CommandAtLimit;
        }
        emit(LinkEvent{kind, now_ms, cmd, code, position, rtt});
    } else {
        // Usually the answer to a request that already timed out. For a release
        // command this is the confirmation that it did run.
        emit(LinkEvent{LinkEvent::Kind::LateReply, now_ms, cmd, code, position});
    }
    update_state(now_ms);
}

void LinkMaster::tick(int64_t now_ms) {
    if (!in_flight_ || now_ms - in_flight_->sent_ms < cfg_.reply_timeout_ms) return;

    const uint8_t cmd = in_flight_->cmd;
    in_flight_.reset();
    misses_in_row_++;
    emit(LinkEvent{cmd == RP_CMD_PING ? LinkEvent::Kind::HeartbeatMissed : LinkEvent::Kind::CommandNoAck,
                   now_ms, cmd});
    update_state(now_ms);
}

void LinkMaster::update_state(int64_t now_ms) {
    LinkState s;
    if (misses_in_row_ >= cfg_.lost_after) {
        s = LinkState::Lost;
    } else if (!ever_answered_) {
        s = LinkState::Waiting;
    } else if (misses_in_row_ == 0) {
        s = LinkState::Ok;
    } else {
        s = LinkState::Unstable;
    }
    if (s == state_) return;

    state_ = s;
    LinkEvent ev{LinkEvent::Kind::StateChanged, now_ms};
    ev.state = s;
    emit(ev);
}

std::vector<LinkEvent> LinkMaster::take_events() {
    return std::exchange(events_, {});
}
