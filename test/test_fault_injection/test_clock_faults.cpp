// Clock faults: millis() wrapping, crossing the 32-bit boundary the packet
// queues truncate to, jumping forward, stepping backward, and the RTC at the
// ends of its range. Traffic must keep flowing and nothing may get stuck in a queue.
//
// Note: on this 64-bit host 'unsigned long' is 64 bits, on the MCUs it is 32.
// Dispatcher does its time arithmetic in unsigned long, the packet queues in
// uint32_t. WrapOfUnsignedLong exercises the Dispatcher's wrap handling. The
// queues' own wrap is exercised by Uint32Boundary (where the host does not
// wrap but the queues do).

#include "Corpus.h"

#include <climits>

using namespace fault;

namespace {

// A sends B a flood text and a direct text. B must get both, and both nodes
// must end up idle with every packet back in its pool.
void exchange(Pair& pr) {
  VirtualAir air;
  air.link(air.add(pr.a.radio), air.add(pr.b.radio));
  TestNode& A = *pr.a.node;
  const uint8_t* s = A.secretFor(pr.b.node->self_id);
  size_t before = pr.b.node->data_msgs.size();

  uint8_t msg[24] = "across the boundary";
  uint8_t no_path[1] = {0};
  pr.a.rtc.t++;
  A.sendFlood(A.createDatagram(PAYLOAD_TYPE_TXT_MSG, pr.b.node->self_id, s, msg, sizeof(msg)), 1500);
  msg[0] ^= 1;
  A.sendDirect(A.createDatagram(PAYLOAD_TYPE_TXT_MSG, pr.b.node->self_id, s, msg, sizeof(msg)), no_path, 0, 3000);
  pr.a.rtc.t++;
  A.sendFlood(pr.a.advert(), 4500);

  EXPECT_TRUE(runUntilQuiet(pr.clock, {&pr.a, &pr.b}, 120000)) << "a packet never left its queue";
  EXPECT_EQ(pr.b.node->data_msgs.size(), before + 2);
  pr.a.expectQuiescent("A");
  pr.b.expectQuiescent("B");
}

}  // namespace

TEST(ClockFaults, WrapOfUnsignedLong) {
  FAULT_ISOLATED({
    Pair pr(1, 16, ULONG_MAX - 2000);   // packets get scheduled across the wrap
    exchange(pr);
    EXPECT_LT(pr.clock.now, 1000000ul) << "test did not actually cross the wrap";
  });
}

TEST(ClockFaults, Uint32Boundary) {
  FAULT_ISOLATED({
    Pair pr(1, 16, 0xFFFFFFFFul - 2000);
    exchange(pr);
  });
}

// A node that sends nothing for more than half the millis() range: ~24.8 days
// on a 32-bit MCU (on this 64-bit host the same code path needs 2^63 ms, so
// the clock moves in steps scaled to ULONG_MAX, with loop() running between
// steps as it would). Its next transmit must not be held back as if it were
// scheduled in the future.
TEST(ClockFaults, TransmitAfterHalfClockRangeOfSilence) {
  FAULT_ISOLATED({
    Pair pr;
    VirtualAir air;
    air.link(air.add(pr.a.radio), air.add(pr.b.radio));
    pr.a.node->sendFlood(pr.a.advert());
    ASSERT_TRUE(runUntilQuiet(pr.clock, {&pr.a, &pr.b}, 60000));
    ASSERT_EQ(pr.a.radio.n_tx_started, 1u);

    const unsigned long step = ULONG_MAX / 256;   // ~4.6 h on a 32-bit MCU
    for (int i = 0; i < 129; i++) {               // just over half the range, in silence
      pr.clock.advance(step);
      pr.a.node->loop();
      pr.b.node->loop();
    }
    pr.a.rtc.t += 10;
    pr.a.node->sendFlood(pr.a.advert());
    EXPECT_TRUE(runUntilQuiet(pr.clock, {&pr.a, &pr.b}, 60000)) << "advert stuck in the send queue";
    EXPECT_EQ(pr.a.radio.n_tx_started, 2u);
    EXPECT_EQ(pr.b.node->adverts.size(), 2u);
  });
}

// Exactly 0xFFFFFFFF: PacketQueue::countBefore() treats that value as "count
// everything", including packets scheduled for the future.
TEST(ClockFaults, Uint32AllOnesInstant) {
  FAULT_ISOLATED({
    VirtualClock clock(0xFFFFFFFFul - 100);
    Rig r(clock, 31);
    r.node->sendFlood(r.advert(), 5000);
    clock.now = 0xFFFFFFFFul;
    r.node->loop();
    EXPECT_EQ(r.radio.n_tx_started, 0u) << "sent ~5 s early";
    EXPECT_TRUE(runUntilQuiet(clock, {&r}, 60000));
    EXPECT_EQ(r.radio.n_tx_started, 1u);
    r.expectQuiescent();
  });
}

// millis() jumps days ahead in one go (e.g. after a long sleep with a clock
// that is not compensated).
TEST(ClockFaults, JumpForward) {
  FAULT_ISOLATED({
    Pair pr;
    VirtualAir air;
    air.link(air.add(pr.a.radio), air.add(pr.b.radio));
    pr.a.node->sendFlood(pr.a.advert(), 10000);
    runFor(pr.clock, {&pr.a, &pr.b}, 100);
    pr.clock.advance(3ul * 24 * 3600 * 1000);
    EXPECT_TRUE(runUntilQuiet(pr.clock, {&pr.a, &pr.b}, 60000));
    EXPECT_EQ(pr.b.node->adverts.size(), 1u);
    pr.a.expectQuiescent("A");
    pr.b.expectQuiescent("B");
  });
}

// millis() steps backwards by 10 s (a monotonic clock that is not). Queued
// packets may be late by the step, but must not be lost or stuck.
TEST(ClockFaults, StepBackward) {
  FAULT_ISOLATED({
    Pair pr(1, 16, 50000);
    VirtualAir air;
    air.link(air.add(pr.a.radio), air.add(pr.b.radio));
    pr.a.node->sendFlood(pr.a.advert(), 2000);
    runFor(pr.clock, {&pr.a, &pr.b}, 500);
    pr.clock.now -= 10000;
    EXPECT_TRUE(runUntilQuiet(pr.clock, {&pr.a, &pr.b}, 60000));
    EXPECT_EQ(pr.b.node->adverts.size(), 1u);
    pr.a.expectQuiescent("A");
    pr.b.expectQuiescent("B");
  });
}

// RTC at 0 and at the top of its range: adverts carry the timestamp and are
// signed over it.
TEST(ClockFaults, RtcExtremes) {
  FAULT_ISOLATED({
    for (uint32_t t : {0u, 1u, 0x7FFFFFFFu, 0xFFFFFFFEu, 0xFFFFFFFFu}) {
      Pair pr;
      VirtualAir air;
      air.link(air.add(pr.a.radio), air.add(pr.b.radio));
      pr.a.rtc.t = t;
      pr.a.node->sendFlood(pr.a.advert());
      EXPECT_TRUE(runUntilQuiet(pr.clock, {&pr.a, &pr.b}, 60000));
      EXPECT_EQ(pr.b.node->adverts.size(), 1u) << "rtc=" << t;
      pr.a.expectQuiescent("A");
      pr.b.expectQuiescent("B");
    }
  });
}
