// Repeater role: what a chain of repeaters does to traffic passing through
// it. Realistic channel (half duplex, collisions, listen-before-talk), LoRa
// airtime at SF8 / 62.5 kHz, and the forwarding policy and defaults of
// examples/simple_repeater (see Repeater.h). The questions are all about
// delay and blocking: how long a message takes, what gets sent twice, and
// what a busy or throttled repeater does to traffic that should go first.

#include "Repeater.h"
#include "Corpus.h"

using namespace fault;

namespace {

// Source sends a REQ to the destination, DIRECT along the repeater chain.
// Returns the time it was handed to the source's queue.
unsigned long sendDirectReq(Chain& c, uint8_t tag) {
  uint8_t data[24];
  memset(data, tag, sizeof(data));
  auto p = c.src().createDatagram(PAYLOAD_TYPE_REQ, c.dst().self_id, c.src().secretFor(c.dst().self_id), data, sizeof(data));
  EXPECT_NE(p, nullptr);
  auto path = c.pathToDst();
  if (p) c.src().sendDirect(p, path.data(), (uint8_t)path.size());
  return c.clock.now;
}

unsigned long sendFloodTxt(Chain& c, uint8_t tag) {
  uint8_t data[24];
  memset(data, tag, sizeof(data));
  auto p = c.src().createDatagram(PAYLOAD_TYPE_TXT_MSG, c.dst().self_id, c.src().secretFor(c.dst().self_id), data, sizeof(data));
  EXPECT_NE(p, nullptr);
  if (p) c.src().sendFlood(p);
  return c.clock.now;
}

// When did the destination get the message tagged 'tag' (0 if it did not)?
unsigned long arrival(TestNode& n, uint8_t tag) {
  for (auto& m : n.data_msgs)
    if (!m.data.empty() && m.data[0] == tag) return m.at;
  return 0;
}

// airtime of the 24-byte datagram above, on the wire
uint32_t msgAirtime(Chain& c) {
  return c.rig(0).radio.getEstAirtimeFor(2 + c.k + 2 + 2 + 32);
}

}  // namespace

// Baseline on a clean chain: every message arrives, and the end-to-end delay
// stays within what the per-hop delays allow.
//   direct: per hop one airtime plus at most 5 * 0.3 = 1.5 airtimes of delay
//   flood:  per hop one airtime plus at most 5 * 0.5 = 2.5 airtimes of delay
class CleanChain : public ::testing::TestWithParam<int> { };

TEST_P(CleanChain, DirectAndFloodArriveInTime) {
  FAULT_ISOLATED({
    const int k = GetParam();
    Chain c(k, 500 + k);
    const uint32_t T = msgAirtime(c);
    const unsigned long slack = 50ul * (k + 1);   // loop step granularity, LBT retries

    unsigned long t0 = sendDirectReq(c, 0xD1);
    ASSERT_TRUE(runUntilQuiet(c.clock, c.all(), 120000, 1));
    unsigned long d = arrival(c.dst(), 0xD1);
    ASSERT_NE(d, 0ul) << "direct message lost on a clean chain";
    EXPECT_LE(d - t0, (k + 1) * T + k * (3 * T / 2) + slack) << "direct over " << k << " hops, T=" << T;

    t0 = sendFloodTxt(c, 0xF1);
    ASSERT_TRUE(runUntilQuiet(c.clock, c.all(), 120000, 1));
    d = arrival(c.dst(), 0xF1);
    ASSERT_NE(d, 0ul) << "flood lost on a clean chain";
    EXPECT_LE(d - t0, (k + 1) * T + k * (5 * T / 2) + slack) << "flood over " << k << " hops, T=" << T;
    c.expectAllQuiescent();
  });
}

INSTANTIATE_TEST_SUITE_P(RepeaterChain, CleanChain, ::testing::Values(1, 2, 4, 6));

// An ACK going back along a direct route, sent the way BaseChatMesh::sendAckTo()
// sends it when multi-ACKs are on: a multipart ACK, then the plain ACK 300 ms
// later. Every repeater must forward that ACK once: one plain ACK, or one
// multipart + plain pair when it does multi-ACKs itself. Forwarding it per
// copy received doubles the ACK airtime on every hop.
class AckForwarding : public ::testing::TestWithParam<int> { };

TEST_P(AckForwarding, EachRepeaterForwardsTheAckOnce) {
  FAULT_ISOLATED({
    RepeaterPrefs rp;
    rp.multi_acks = (uint8_t)GetParam();
    Chain c(4, 600 + GetParam(), rp);
    const uint32_t crc = 0xA1B2C3D4;
    auto path = c.pathToSrc();
    TestNode& D = c.dst();
    auto a1 = D.createMultiAck(crc, 1);
    ASSERT_NE(a1, nullptr);
    D.sendDirect(a1, path.data(), (uint8_t)path.size(), 200);
    auto a2 = D.createAck(crc);
    ASSERT_NE(a2, nullptr);
    D.sendDirect(a2, path.data(), (uint8_t)path.size(), 500);

    ASSERT_TRUE(runUntilQuiet(c.clock, c.all(), 120000, 1));
    EXPECT_NE(std::find(c.src().acks.begin(), c.src().acks.end(), crc), c.src().acks.end()) << "ACK never arrived";
    const int expected = rp.multi_acks ? 2 : 1;
    for (int i = 1; i <= c.k; i++)
      EXPECT_LE(countAckTx(c.rig(i).radio, crc), expected) << "repeater " << i << " (multi_acks=" << (int)rp.multi_acks << ")";
    c.expectAllQuiescent();
  });
}

INSTANTIATE_TEST_SUITE_P(RepeaterChain, AckForwarding, ::testing::Values(0, 1));

// ...and an ACK sent as a lone multipart copy (its plain follow-up lost) still
// gets all the way back.
TEST(RepeaterChain, LoneMultipartAckStillArrives) {
  FAULT_ISOLATED({
    Chain c(3, 650);
    const uint32_t crc = 0x0D15EA5E;
    auto path = c.pathToSrc();
    auto a1 = c.dst().createMultiAck(crc, 1);
    ASSERT_NE(a1, nullptr);
    c.dst().sendDirect(a1, path.data(), (uint8_t)path.size(), 200);
    ASSERT_TRUE(runUntilQuiet(c.clock, c.all(), 120000, 1));
    EXPECT_NE(std::find(c.src().acks.begin(), c.src().acks.end(), crc), c.src().acks.end()) << "ACK never arrived";
    c.expectAllQuiescent();
  });
}

// A repeater held back by its airtime budget (airtime factor 9 = 10% duty
// cycle, as on EU 10% sub-bands) while a neighbour floods it faster than it
// may transmit. Floods pile up in its queue. Direct traffic through it (DMs,
// ACKs, path returns) has the highest priority and must still go first.
namespace {

struct ThrottledRepeater {
  Chain c;
  Rig* flooder;
  explicit ThrottledRepeater(uint64_t seed) : c(1, seed, prefs()) {
    // a busy neighbour of the repeater that the source hears too (no hidden terminal)
    c.rigs.emplace_back(new Rig(c.clock, seed + 99, 16));
    flooder = c.rigs.back().get();
    flooder->radio.faults.lora_sf = 8;
    flooder->node->repeater = false;
    int f = c.air.add(flooder->radio);
    c.air.link(f, 1);
    c.air.link(f, 0);
  }
  static RepeaterPrefs prefs() {
    RepeaterPrefs rp;
    rp.airtime_factor = 9.0f;
    rp.duty_cycle_window_ms = 60000;   // a short window so the budget runs dry within the test
    return rp;
  }
  void floodFor(unsigned long ms) {   // one advert every 1.5 s, far more than 10% of the channel
    for (unsigned long t = 0; t < ms; t += 1500) {
      flooder->node->sendFlood(flooder->advert());
      runFor(c.clock, c.all(), 1500, 1);
    }
  }
  Rig& repeater() { return c.rig(1); }
};

}  // namespace

TEST(RepeaterChain, ThrottledRepeaterSendsDirectTrafficFirst) {
  FAULT_ISOLATED({
    ThrottledRepeater tr(700);
    tr.floodFor(6000);
    std::vector<std::pair<uint8_t, unsigned long>> sent;
    for (int i = 0; i < 6; i++) {
      uint8_t tag = (uint8_t)(0x40 + i);
      sent.push_back({tag, sendDirectReq(tr.c, tag)});
      tr.floodFor(4500);
    }
    runFor(tr.c.clock, tr.c.all(), 12000, 1);
    ASSERT_GT(tr.repeater().mgr.getFreeCount(), 0) << "pool ran full, this test is about priority only";
    // at 10% duty the repeater needs budget for a max-size packet: ~0.72 s of airtime, ~7.2 s to refill
    for (auto& s : sent) {
      unsigned long at = arrival(tr.c.dst(), s.first);
      ASSERT_NE(at, 0ul) << "direct message " << (int)s.first << " never arrived";
      EXPECT_LE(at - s.second, 10000ul) << "direct message " << (int)s.first << " waited behind floods";
    }
  });
}

// The same repeater once its pool is full of queued floods. A direct frame
// now finds no free packet to be received into and is dropped, although it
// would have gone out before every flood in that queue.
TEST(RepeaterChain, ThrottledRepeaterWithFullPoolStillForwardsDirectTraffic) {
  FAULT_ISOLATED({
    ThrottledRepeater tr(710);
    for (int i = 0; i < 120 && tr.repeater().mgr.getFreeCount() > 0; i++) tr.floodFor(1500);
    ASSERT_EQ(tr.repeater().mgr.getFreeCount(), 0) << "could not fill the repeater's pool";

    std::vector<uint8_t> sent;
    for (int i = 0; i < 8; i++) {
      uint8_t tag = (uint8_t)(0x60 + i);
      sendDirectReq(tr.c, tag);
      sent.push_back(tag);
      tr.floodFor(7500);
    }
    runFor(tr.c.clock, tr.c.all(), 30000, 2);
    int arrived = 0;
    for (uint8_t tag : sent) if (arrival(tr.c.dst(), tag)) arrived++;
    // one may legitimately be lost on air (the repeater was transmitting when it came in)
    EXPECT_GE(arrived, (int)sent.size() - 1) << "direct messages dropped by a repeater whose pool is full of floods"
                                             << " (" << arrived << " of " << sent.size() << " arrived)";
  });
}

// The pool-full eviction in detail, on a repeater that never gets to transmit
// (its budget never covers a send): only a frame routed through this node may
// push out a queued flood, and queued direct traffic is never pushed out.
TEST(RepeaterChain, FullPoolMakesRoomOnlyForTrafficRoutedThroughIt) {
  FAULT_ISOLATED({
    VirtualClock clock;
    RepeaterPrefs rp;
    rp.airtime_factor = 9.0f;
    rp.duty_cycle_window_ms = 60000;
    Rig rep(clock, 900, 4, nullptr, RepeaterNode::factory(rp));
    rep.radio.faults.airtime_override = 10000000;   // budget never covers a max-size packet: nothing is sent
    Rig other(clock, 901, 16);
    const uint8_t me = rep.node->self_id.pub_key[0];
    const uint8_t not_me = (uint8_t)(me ^ 0x5A);
    uint8_t data[16] = {1, 2, 3};
    other.node->addPeer(rep.node->self_id);
    const uint8_t* sec = other.node->secretFor(rep.node->self_id);
    auto feed = [&](const std::vector<uint8_t>& f) { rep.radio.inject(f); rep.node->loop(); clock.advance(1); };
    auto directVia = [&](uint8_t hop, uint8_t tag) {
      data[0] = tag;
      return finish(other, other.node->createDatagram(PAYLOAD_TYPE_REQ, rep.node->self_id, sec, data, sizeof(data)),
                    ROUTE_TYPE_DIRECT, {hop, 0x33});
    };

    for (int i = 0; i < 4; i++) feed(finish(other, other.advert(), ROUTE_TYPE_FLOOD, {0x10}));
    ASSERT_EQ(rep.mgr.getFreeCount(), 0);
    ASSERT_EQ(rep.mgr.getOutboundTotal(), 4);

    feed(directVia(not_me, 0xA1));   // overheard, the next hop is someone else
    feed(finish(other, other.advert(), ROUTE_TYPE_DIRECT));   // zero-hop broadcast
    EXPECT_EQ(rep.mgr.getOutboundTotal(), 4) << "a frame not routed through this node displaced a queued flood";

    for (int i = 0; i < 4; i++) feed(directVia(me, (uint8_t)(0xB0 + i)));   // routed through us: each takes a flood's slot
    EXPECT_EQ(rep.mgr.getOutboundTotal(), 4);
    int direct_queued = 0;
    for (int i = 0; i < rep.mgr.getOutboundTotal(); i++)
      if (rep.mgr.getOutboundByIdx(i)->isRouteDirect()) direct_queued++;
    EXPECT_EQ(direct_queued, 4) << "routed-through frames did not replace the queued floods";

    feed(directVia(me, 0xC0));   // pool now full of direct traffic: nothing may be pushed out
    direct_queued = 0;
    for (int i = 0; i < rep.mgr.getOutboundTotal(); i++)
      if (rep.mgr.getOutboundByIdx(i)->isRouteDirect()) direct_queued++;
    EXPECT_EQ(direct_queued, 4);
    EXPECT_TRUE(rep.mgr.violations.empty());
  });
}

// A throttled repeater's delay is set by how fast its TX budget refills: at
// 1 / (1 + airtime_factor) of elapsed time. Measured over 10 s after the
// budget has been spent, at loop periods of 1 ms (a spinning main loop) and
// 7 ms (a loop that also does some work).
class BudgetRefill : public ::testing::TestWithParam<std::tuple<float, int>> { };

TEST_P(BudgetRefill, MatchesTheConfiguredDutyCycle) {
  FAULT_ISOLATED({
    const float af = std::get<0>(GetParam());
    const int step = std::get<1>(GetParam());
    VirtualClock clock;
    RepeaterPrefs rp;
    rp.airtime_factor = af;
    rp.duty_cycle_window_ms = 60000;
    Rig r(clock, 950, 8, nullptr, RepeaterNode::factory(rp));
    const double duty = 1.0 / (1.0 + af);
    const unsigned long max_budget = (unsigned long)(60000 * duty);
    r.radio.faults.airtime_override = (long)max_budget;   // one send spends the whole budget
    r.node->sendFlood(r.advert());
    r.node->sendFlood(r.advert());   // the second one has to wait for the budget to refill
    for (int i = 0; i < 200000 && r.radio.n_tx_started < 1; i++) { clock.advance(1); r.node->loop(); }
    for (int i = 0; i < 200000 && r.radio.isSending(); i++) { clock.advance(1); r.node->loop(); }
    ASSERT_EQ(r.radio.n_tx_started, 1u);
    clock.advance(1);
    r.node->loop();
    const unsigned long b0 = r.node->getRemainingTxBudget();
    for (int t = 0; t < 10000; t += step) { clock.advance(step); r.node->loop(); }
    ASSERT_EQ(r.radio.n_tx_started, 1u) << "sent again within the window, cannot measure";
    const double gained = (double)(r.node->getRemainingTxBudget() - b0);
    EXPECT_GE(gained, 0.97 * 10000 * duty) << "airtime_factor " << af << ", loop every " << step
                                           << " ms: budget refilled " << gained << " ms in 10 s, expected "
                                           << 10000 * duty;
    EXPECT_LE(gained, 1.03 * 10000 * duty + 1) << "airtime_factor " << af << ", loop every " << step
                                               << " ms: budget over-refilled to " << gained << " ms in 10 s";
  });
}

INSTANTIATE_TEST_SUITE_P(RepeaterChain, BudgetRefill, ::testing::Combine(
    ::testing::Values(0.5f, 1.0f, 1.5f, 2.0f, 3.0f, 9.0f), ::testing::Values(1, 7)));

// Wider path hashes (2 and 3 bytes per hop, path_hash_mode 1 and 2) through
// the same chain: a direct REQ out, its ACK back along the reversed path, and
// a flood. Each repeater must recognise itself, strip its own hash and pass
// the packet on, once.
class HashSizeChain : public ::testing::TestWithParam<int> { };

TEST_P(HashSizeChain, DirectAckAndFloodGetThrough) {
  FAULT_ISOLATED({
    const uint8_t sz = (uint8_t)GetParam();
    Chain c(4, 1100 + sz);
    std::vector<uint8_t> out, back;
    for (int i = 1; i <= c.k; i++) out.insert(out.end(), c.rig(i).node->self_id.pub_key, c.rig(i).node->self_id.pub_key + sz);
    for (int i = c.k; i >= 1; i--) back.insert(back.end(), c.rig(i).node->self_id.pub_key, c.rig(i).node->self_id.pub_key + sz);
    const uint8_t enc = (uint8_t)(((sz - 1) << 6) | c.k);

    uint8_t data[24];
    memset(data, 0xE1, sizeof(data));
    auto p = c.src().createDatagram(PAYLOAD_TYPE_REQ, c.dst().self_id, c.src().secretFor(c.dst().self_id), data, sizeof(data));
    ASSERT_NE(p, nullptr);
    c.src().sendDirect(p, out.data(), enc);
    ASSERT_TRUE(runUntilQuiet(c.clock, c.all(), 120000, 1));
    EXPECT_NE(arrival(c.dst(), 0xE1), 0ul) << "direct REQ with " << (int)sz << "-byte hashes lost";

    const uint32_t crc = 0x5EED0000u + sz;
    auto a = c.dst().createAck(crc);
    ASSERT_NE(a, nullptr);
    c.dst().sendDirect(a, back.data(), enc);
    ASSERT_TRUE(runUntilQuiet(c.clock, c.all(), 120000, 1));
    EXPECT_NE(std::find(c.src().acks.begin(), c.src().acks.end(), crc), c.src().acks.end())
        << "ACK with " << (int)sz << "-byte hashes lost";
    for (int i = 1; i <= c.k; i++) EXPECT_LE(countAckTx(c.rig(i).radio, crc), 1) << "repeater " << i;

    memset(data, 0xE2, sizeof(data));
    auto f = c.src().createDatagram(PAYLOAD_TYPE_TXT_MSG, c.dst().self_id, c.src().secretFor(c.dst().self_id), data, sizeof(data));
    ASSERT_NE(f, nullptr);
    c.src().sendFlood(f, kNoDelay, sz);
    ASSERT_TRUE(runUntilQuiet(c.clock, c.all(), 120000, 1));
    EXPECT_NE(arrival(c.dst(), 0xE2), 0ul) << "flood with " << (int)sz << "-byte hashes lost";
    c.expectAllQuiescent();
  });
}

INSTANTIATE_TEST_SUITE_P(RepeaterChain, HashSizeChain, ::testing::Values(1, 2, 3));
