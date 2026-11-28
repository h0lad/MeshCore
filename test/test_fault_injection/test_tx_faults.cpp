// Transmit-path and radio-state faults: failed or hung transmits, a channel
// that never clears, a radio stuck outside RX, nonsense airtime. The node must
// keep its pool intact, raise the right error flags, and recover once the
// fault goes away.

#include "Corpus.h"

using namespace fault;

namespace {

// Queue 'n' adverts for flood.
void queueAdverts(Rig& r, int n) {
  for (int i = 0; i < n; i++) {
    r.rtc.t++;   // distinct timestamps -> distinct packet hashes
    auto p = r.advert();
    if (p) r.node->sendFlood(p);
  }
}

}  // namespace

TEST(TxFaults, StartSendAlwaysFailsThenRecovers) {
  FAULT_ISOLATED({
    VirtualClock clock;
    Rig r(clock, 11);
    r.radio.faults.tx_start_fail = 1.0;
    queueAdverts(r, 10);
    runUntilQuiet(clock, {&r}, 120000);
    EXPECT_EQ(r.radio.n_tx_started, 0u);
    EXPECT_GE(r.radio.n_tx_start_failed, 10u);
    r.expectQuiescent("after failed sends");

    r.radio.faults.tx_start_fail = 0;
    queueAdverts(r, 3);
    runUntilQuiet(clock, {&r}, 120000);
    EXPECT_EQ(r.radio.n_tx_started, 3u);
    r.expectQuiescent("after recovery");
  });
}

TEST(TxFaults, FlakyStartSend) {
  FAULT_ISOLATED({
    VirtualClock clock;
    Rig r(clock, 12);
    r.radio.faults.tx_start_fail = 0.5;
    queueAdverts(r, 12);
    runUntilQuiet(clock, {&r}, 300000);
    EXPECT_EQ(r.radio.n_tx_started + r.radio.n_tx_start_failed, 12u);
    r.expectQuiescent();
  });
}

// The TX-done interrupt never arrives. Each send must time out and give its
// packet back, and the dispatcher must not stay wedged.
TEST(TxFaults, SendNeverCompletes) {
  FAULT_ISOLATED({
    VirtualClock clock;
    Rig r(clock, 13);
    r.radio.faults.tx_never_completes = true;
    queueAdverts(r, 5);
    runUntilQuiet(clock, {&r}, 300000);
    EXPECT_EQ(r.radio.n_tx_started, 5u);   // every one was attempted, none blocked the next
    r.expectQuiescent("after timeouts");

    r.radio.faults.tx_never_completes = false;
    queueAdverts(r, 2);
    EXPECT_TRUE(runUntilQuiet(clock, {&r}, 120000));
    EXPECT_EQ(r.radio.n_tx_started, 7u);
    r.expectQuiescent("after recovery");
  });
}

// CAD / listen-before-talk says busy forever. The dispatcher gives up waiting
// after its max CAD duration, flags it, and transmits anyway.
TEST(TxFaults, ChannelBusyForever) {
  FAULT_ISOLATED({
    VirtualClock clock;
    Rig r(clock, 14);
    r.radio.faults.channel_busy = true;
    queueAdverts(r, 1);
    runFor(clock, {&r}, 3000);
    EXPECT_EQ(r.radio.n_tx_started, 0u) << "should still be deferring to the busy channel";
    EXPECT_TRUE(runUntilQuiet(clock, {&r}, 60000));
    EXPECT_EQ(r.radio.n_tx_started, 1u);
    EXPECT_TRUE(r.node->errFlags() & ERR_EVENT_CAD_TIMEOUT);
    r.expectQuiescent();
  });
}

// Radio never returns to RX. The dispatcher must flag it and not claim idle.
TEST(TxFaults, RadioStuckOutsideRx) {
  FAULT_ISOLATED({
    VirtualClock clock;
    Rig r(clock, 15);
    r.radio.faults.stuck_not_in_rx = true;
    runFor(clock, {&r}, 10000);
    EXPECT_TRUE(r.node->errFlags() & ERR_EVENT_STARTRX_TIMEOUT);
    EXPECT_FALSE(r.node->isIdle());
    r.radio.faults.stuck_not_in_rx = false;
    runFor(clock, {&r}, 100);
    EXPECT_TRUE(r.node->isIdle());
    r.expectQuiescent();
  });
}

// Airtime estimates of zero and of garbage. Either the packet goes out or it
// stays queued, but nothing may overflow or leak.
class AirtimeExtremes : public ::testing::TestWithParam<long> { };

TEST_P(AirtimeExtremes, SendAndReceive) {
  FAULT_ISOLATED({
    Pair pr;
    auto corpus = buildCorpus(pr);
    pr.a.radio.faults.airtime_override = GetParam();
    pr.b.radio.faults.airtime_override = GetParam();
    VirtualAir air;
    air.link(air.add(pr.a.radio), air.add(pr.b.radio));
    queueAdverts(pr.a, 3);
    for (auto& f : corpus) pr.b.radio.inject(f.bytes);
    runFor(pr.clock, {&pr.a, &pr.b}, 120000, 20);
    EXPECT_TRUE(pr.a.mgr.violations.empty());
    EXPECT_TRUE(pr.b.mgr.violations.empty());
  });
}

INSTANTIATE_TEST_SUITE_P(TxFaults, AirtimeExtremes, ::testing::Values(
    0L, 1L, 60000L,             // plausible: instant, tiny, SF12 at a narrow bandwidth
    0x7FFFFFFFL, 0xFFFFFFFFL)); // garbage

// More sends than the pool holds: allocation fails cleanly, ERR_EVENT_FULL is
// raised, and everything that was queued still drains.
TEST(TxFaults, MoreSendsThanPoolSlots) {
  FAULT_ISOLATED({
    VirtualClock clock;
    Rig r(clock, 16, 8);
    int created = 0;
    for (int i = 0; i < 30; i++) {
      r.rtc.t++;
      auto p = r.advert();
      if (p) { created++; r.node->sendFlood(p); }
    }
    EXPECT_EQ(created, 8);
    EXPECT_TRUE(r.node->errFlags() & ERR_EVENT_FULL);
    EXPECT_TRUE(runUntilQuiet(clock, {&r}, 300000));
    EXPECT_EQ(r.radio.n_tx_started, 8u);
    r.expectQuiescent();
  });
}
