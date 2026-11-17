// test_link_master.cpp - unit test of the transmitter's request/answer logic.
// No hardware: the test plays the receiver and moves the clock by hand.
// Exit code 0 = all passed.

#include <cstdio>
#include <vector>

#include "link_master.hpp"

static int g_failed = 0;
static int g_checks = 0;

#define CHECK(cond)                                                                \
    do {                                                                           \
        g_checks++;                                                                \
        if (!(cond)) {                                                             \
            g_failed++;                                                            \
            std::printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);          \
        }                                                                          \
    } while (0)

using K = LinkEvent::Kind;

static LinkMaster::Config cfg() {
    LinkMaster::Config c;
    c.heartbeat_period_ms = 2000;
    c.reply_timeout_ms    = 1500;
    c.turnaround_ms       = 50;
    c.lost_after          = 3;
    return c;
}

static void feed(LinkMaster& m, std::vector<uint8_t> bytes, int64_t t) {
    for (uint8_t b : bytes) m.on_rx(b, t);
}

static bool has(const std::vector<LinkEvent>& evs, K kind) {
    for (const auto& e : evs)
        if (e.kind == kind) return true;
    return false;
}

static const LinkEvent* find(const std::vector<LinkEvent>& evs, K kind) {
    for (const auto& e : evs)
        if (e.kind == kind) return &e;
    return nullptr;
}

static void test_protocol_values() {
    std::printf("protocol values\n");
    const uint8_t cmds[] = {RP_CMD_PING, RP_CMD_RELEASE_LEFT, RP_CMD_RELEASE_RIGHT};
    for (uint8_t a : cmds) {
        CHECK(a >= 0x80);                    // never ASCII text
        CHECK(!(a >= 0xC0 && a <= 0xCF));    // not an E32 configuration byte
        CHECK(!rp_is_reply_code(a));
        for (uint8_t b : cmds)
            if (a != b) CHECK(__builtin_popcount(a ^ b) >= 4);  // one bit error can't swap them
    }
    for (int code = 0; code < 256; code++)
        if (rp_is_reply_code(uint8_t(code))) CHECK(code > RP_POS_MAX);  // never mistaken for a position
}

static void test_parser() {
    std::printf("reply parser\n");
    rp_parser_t p;
    rp_parser_reset(&p);
    uint8_t code = 0, pos = 0;

    CHECK(!rp_parser_feed(&p, RP_RSP_PONG, &code, &pos));
    CHECK(rp_parser_feed(&p, 90, &code, &pos));
    CHECK(code == RP_RSP_PONG && pos == 90);

    // Garbage, then a reply: only the reply counts.
    const uint8_t junk[] = {0x01, 0x00, 0x00, 0x00, 0xC1, 0xC1, 0xC1, 0xFF};
    for (uint8_t b : junk) CHECK(!rp_parser_feed(&p, b, &code, &pos));
    CHECK(!rp_parser_feed(&p, RP_RSP_LEFT_DONE, &code, &pos));
    CHECK(rp_parser_feed(&p, 135, &code, &pos));
    CHECK(code == RP_RSP_LEFT_DONE && pos == 135);

    // A code whose position byte is out of range is dropped.
    CHECK(!rp_parser_feed(&p, RP_RSP_PONG, &code, &pos));
    CHECK(!rp_parser_feed(&p, 200, &code, &pos));
    CHECK(!rp_parser_feed(&p, 90, &code, &pos));

    // An unfinished reply followed by a new one: the new one wins.
    CHECK(!rp_parser_feed(&p, RP_RSP_PONG, &code, &pos));
    CHECK(!rp_parser_feed(&p, RP_RSP_RIGHT_LIMIT, &code, &pos));
    CHECK(rp_parser_feed(&p, 0, &code, &pos));
    CHECK(code == RP_RSP_RIGHT_LIMIT && pos == 0);

    CHECK(rp_reply_command(RP_RSP_PONG) == RP_CMD_PING);
    CHECK(rp_reply_command(RP_RSP_LEFT_LIMIT) == RP_CMD_RELEASE_LEFT);
    CHECK(rp_reply_command(RP_RSP_RIGHT_DONE) == RP_CMD_RELEASE_RIGHT);
    CHECK(rp_reply_command(0x42) == 0);
}

static void test_heartbeat() {
    std::printf("heartbeat and link up\n");
    LinkMaster m(cfg());
    CHECK(m.state() == LinkState::Waiting);
    CHECK(!m.position());

    auto b = m.next_tx(0);
    CHECK(b && *b == RP_CMD_PING);
    CHECK(!m.next_tx(10));  // one request at a time

    feed(m, {RP_RSP_PONG, 90}, 600);
    auto ev = m.take_events();
    const LinkEvent* hb = find(ev, K::HeartbeatOk);
    CHECK(hb && hb->rtt_ms == 600 && hb->position == 90);
    CHECK(has(ev, K::StateChanged));
    CHECK(m.state() == LinkState::Ok);
    CHECK(m.position() && *m.position() == 90);
    CHECK(m.last_rtt_ms() == 600);

    CHECK(!m.next_tx(1999));  // period counts from the last request
    b = m.next_tx(2000);
    CHECK(b && *b == RP_CMD_PING);
    CHECK(m.requests_sent() == 2 && m.requests_answered() == 1);
}

static void test_split_reply() {
    std::printf("reply split over two reads, with junk before it\n");
    LinkMaster m(cfg());
    m.next_tx(0);
    feed(m, {0x01, 0x00, RP_RSP_PONG}, 300);
    CHECK(m.state() == LinkState::Waiting);
    feed(m, {45}, 310);
    CHECK(m.state() == LinkState::Ok);
    CHECK(*m.position() == 45);
}

static void test_command_flow() {
    std::printf("release command: queued behind a heartbeat, then answered\n");
    LinkMaster m(cfg());
    m.next_tx(0);                              // PING in flight
    CHECK(m.request(RP_CMD_RELEASE_LEFT));
    CHECK(!m.request(RP_CMD_RELEASE_RIGHT));   // busy
    CHECK(!m.request(RP_CMD_PING));            // not a release command
    CHECK(m.pending_command() == RP_CMD_RELEASE_LEFT && !m.command_in_flight());
    CHECK(!m.next_tx(100));                    // still waiting for the PONG

    feed(m, {RP_RSP_PONG, 90}, 500);
    CHECK(!m.next_tx(520));                    // turnaround pause
    auto b = m.next_tx(550);
    CHECK(b && *b == RP_CMD_RELEASE_LEFT);
    CHECK(m.command_in_flight());
    CHECK(has(m.take_events(), K::CommandSent));

    feed(m, {RP_RSP_LEFT_DONE, 135}, 1150);
    auto ev = m.take_events();
    const LinkEvent* done = find(ev, K::CommandDone);
    CHECK(done && done->command == RP_CMD_RELEASE_LEFT && done->position == 135 && done->rtt_ms == 600);
    CHECK(!m.command_busy());
    CHECK(*m.position() == 135);

    // Command first, before any heartbeat: it goes out at once.
    LinkMaster m2(cfg());
    CHECK(m2.request(RP_CMD_RELEASE_RIGHT));
    b = m2.next_tx(0);
    CHECK(b && *b == RP_CMD_RELEASE_RIGHT);
    feed(m2, {RP_RSP_RIGHT_LIMIT, 0}, 400);
    ev = m2.take_events();
    const LinkEvent* lim = find(ev, K::CommandAtLimit);
    CHECK(lim && lim->command == RP_CMD_RELEASE_RIGHT && lim->position == 0);
    CHECK(m2.state() == LinkState::Ok);
}

static void test_wrong_answer_does_not_complete() {
    std::printf("an answer to another request doesn't complete the one in flight\n");
    LinkMaster m(cfg());
    m.request(RP_CMD_RELEASE_LEFT);
    m.next_tx(0);
    feed(m, {RP_RSP_PONG, 90}, 300);  // e.g. a late answer to an older PING
    auto ev = m.take_events();
    CHECK(has(ev, K::LateReply));
    CHECK(!has(ev, K::CommandDone));
    CHECK(m.command_in_flight());
    feed(m, {RP_RSP_LEFT_DONE, 135}, 600);
    CHECK(has(m.take_events(), K::CommandDone));
}

static void test_timeouts_and_lost() {
    std::printf("timeouts: UNSTABLE, LOST, recovery\n");
    LinkMaster m(cfg());
    m.next_tx(0);
    feed(m, {RP_RSP_PONG, 90}, 500);
    m.take_events();

    int64_t t = 2000;
    for (int miss = 1; miss <= 3; miss++) {
        CHECK(m.next_tx(t));
        m.tick(t + 1499);
        CHECK(m.consecutive_misses() == miss - 1);  // not yet
        m.tick(t + 1500);
        CHECK(m.consecutive_misses() == miss);
        auto ev = m.take_events();
        CHECK(has(ev, K::HeartbeatMissed));
        if (miss < 3) CHECK(m.state() == LinkState::Unstable);
        t += 2000;
    }
    CHECK(m.state() == LinkState::Lost);
    CHECK(*m.position() == 90);  // last known position is kept

    CHECK(m.next_tx(t));
    feed(m, {RP_RSP_PONG, 90}, t + 400);
    auto ev = m.take_events();
    const LinkEvent* sc = find(ev, K::StateChanged);
    CHECK(sc && sc->state == LinkState::Ok);
    CHECK(m.consecutive_misses() == 0);

    // Never answered at all: WAITING, then LOST (not UNSTABLE).
    LinkMaster w(cfg());
    t = 0;
    for (int i = 0; i < 3; i++) {
        w.next_tx(t);
        w.tick(t + 1500);
        if (i < 2) CHECK(w.state() == LinkState::Waiting);
        t += 2000;
    }
    CHECK(w.state() == LinkState::Lost);
}

static void test_command_not_repeated() {
    std::printf("a release command without answer is NOT sent again\n");
    LinkMaster m(cfg());
    m.next_tx(0);
    feed(m, {RP_RSP_PONG, 90}, 500);
    m.request(RP_CMD_RELEASE_LEFT);
    CHECK(m.next_tx(600) == RP_CMD_RELEASE_LEFT);
    m.tick(2100);
    auto ev = m.take_events();
    const LinkEvent* na = find(ev, K::CommandNoAck);
    CHECK(na && na->command == RP_CMD_RELEASE_LEFT);
    CHECK(!m.command_busy());
    CHECK(m.state() == LinkState::Unstable);

    // Everything sent afterwards is a heartbeat, never the command again.
    int64_t t = 2600;
    for (int i = 0; i < 5; i++, t += 2000) {
        const auto b = m.next_tx(t);
        CHECK(b && *b == RP_CMD_PING);
        m.tick(t + 1500);
    }

    // The answer arrives late: reported as LateReply, position updated, link alive.
    LinkMaster l(cfg());
    l.request(RP_CMD_RELEASE_LEFT);
    l.next_tx(0);
    l.tick(1500);
    l.take_events();
    feed(l, {RP_RSP_LEFT_DONE, 135}, 1700);
    ev = l.take_events();
    const LinkEvent* late = find(ev, K::LateReply);
    CHECK(late && late->command == RP_CMD_RELEASE_LEFT && late->code == RP_RSP_LEFT_DONE && late->position == 135);
    CHECK(*l.position() == 135);
    CHECK(l.state() == LinkState::Ok);
}

int main() {
    test_protocol_values();
    test_parser();
    test_heartbeat();
    test_split_reply();
    test_command_flow();
    test_wrong_answer_does_not_complete();
    test_timeouts_and_lost();
    test_command_not_repeated();

    std::printf("\n%d checks, %d failed\n", g_checks, g_failed);
    return g_failed == 0 ? 0 : 1;
}
