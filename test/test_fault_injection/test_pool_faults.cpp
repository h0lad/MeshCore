// Packet-pool faults: allocation failing at random or at one precise call,
// and API calls the core is expected to reject. Every packet must end up back
// in the pool exactly once.

#include "Corpus.h"

#include <gtest/gtest-spi.h>

using namespace fault;

// Sanity: the tracker notices misuse (otherwise the tests below prove nothing).
TEST(PoolFaults, TrackerCatchesDoubleFreeAndLeak) {
  VirtualClock clock;
  Rig r(clock, 21, 4);
  auto p = r.mgr.allocNew();
  ASSERT_NE(p, nullptr);
  EXPECT_EQ(r.mgr.countFree(), 3);   // the leak a test would see
  r.mgr.free(p);
  EXPECT_NONFATAL_FAILURE(r.mgr.free(p), "double free");
  r.mgr.violations.clear();
  EXPECT_EQ(r.mgr.getFreeCount(), 4) << "a rejected double free must not reach the real pool";
}

// Random allocation failures while receiving and forwarding the whole corpus.
TEST(PoolFaults, RandomAllocFailuresOnReceive) {
  FAULT_ISOLATED({
    Pair pr;
    auto corpus = buildCorpus(pr);
    pr.b.mgr.alloc_fail = 0.3;
    for (int round = 0; round < 30; round++) {
      for (auto& f : corpus) pr.b.radio.inject(f.bytes);
      runUntilQuiet(pr.clock, {&pr.b}, 30000);
    }
    EXPECT_GT(pr.b.mgr.n_alloc_injected_failures, 0u);
    pr.b.mgr.alloc_fail = 0;
    pr.b.expectQuiescent();
  });
}

// Fail exactly the k-th allocation after a frame arrives, for k = 1..4. That
// hits the receive buffer itself, then each allocation a handler makes while
// answering (path return, forwarded ACK, multipart ACK, ...).
TEST(PoolFaults, EachAllocationPointFailsOnce) {
  FAULT_ISOLATED({
    Pair probe;
    auto corpus = buildCorpus(probe);
    for (auto& f : corpus) {
      for (uint32_t k = 1; k <= 4; k++) {
        Pair pr;                       // fresh node: nothing seen yet, so the frame is handled in full
        pr.b.node->repeater = true;
        pr.b.mgr.fail_at = {pr.b.mgr.n_allocs + k};
        pr.b.radio.inject(f.bytes);
        runUntilQuiet(pr.clock, {&pr.b}, 30000);
        pr.b.expectQuiescent((f.name + " k=" + std::to_string(k)).c_str());
      }
    }
  });
}

// Mesh::sendFlood() refuses TRACE packets and out-of-range path hash sizes.
// A refused packet must still go back to the pool, or each refusal leaks one.
TEST(PoolFaults, RefusedFloodSendReturnsPacket) {
  FAULT_ISOLATED({
    VirtualClock clock;
    Rig r(clock, 22, 8);

    // (NULL checks as in real callers: once refusals leak, the pool runs dry)
    if (auto t = r.node->createTrace(1, 2, 0)) r.node->sendFlood(t);
    uint16_t codes[2] = {1, 2};
    if (auto t = r.node->createTrace(3, 4, 0)) r.node->sendFlood(t, codes);
    for (uint8_t bad_size : {0, 4, 5, 255}) {
      if (auto a = r.advert()) r.node->sendFlood(a, kNoDelay, bad_size);
      if (auto a = r.advert()) r.node->sendFlood(a, codes, kNoDelay, bad_size);
    }
    runUntilQuiet(clock, {&r}, 60000);
    r.expectQuiescent();
  });
}

// What a persistent leak means in practice: a companion whose stored
// path_hash_mode got corrupted calls sendFlood(pkt, delay, mode + 1) with an
// out-of-range size on every flood. Once the pool is gone the node cannot even
// receive.
TEST(PoolFaults, CorruptPathHashModeStarvesTheNode) {
  FAULT_ISOLATED({
    Pair pr(5, 16);
    auto corpus = buildCorpus(pr);
    uint8_t corrupt_path_hash_mode = 7;   // e.g. a bit-rotted prefs byte
    for (int i = 0; i < 20; i++) {
      pr.b.rtc.t++;
      auto p = pr.b.advert();
      if (p) pr.b.node->sendFlood(p, kNoDelay, corrupt_path_hash_mode + 1);
    }
    runUntilQuiet(pr.clock, {&pr.b}, 60000);
    size_t before = pr.b.node->data_msgs.size();
    pr.b.radio.inject(corpus[1].bytes);   // txt/flood addressed to B
    runUntilQuiet(pr.clock, {&pr.b}, 60000);
    EXPECT_EQ(pr.b.node->data_msgs.size(), before + 1) << "node can no longer receive";
    pr.b.expectQuiescent();
  });
}

// Dispatcher::sendPacket() refuses invalid packets, and those must be freed too.
TEST(PoolFaults, RefusedInvalidPacketReturnsToPool) {
  FAULT_ISOLATED({
    VirtualClock clock;
    Rig r(clock, 23, 4);
    auto p = r.node->obtainNewPacket();
    p->header = ROUTE_TYPE_FLOOD | (PAYLOAD_TYPE_RAW_CUSTOM << PH_TYPE_SHIFT);
    p->path_len = 0xC0;            // hash size 4: reserved
    p->payload_len = 10;
    r.node->sendPacket(p, 0);
    auto q = r.node->obtainNewPacket();
    q->header = ROUTE_TYPE_FLOOD | (PAYLOAD_TYPE_RAW_CUSTOM << PH_TYPE_SHIFT);
    q->path_len = 0;
    q->payload_len = MAX_PACKET_PAYLOAD + 1;
    r.node->sendPacket(q, 0);
    runUntilQuiet(clock, {&r}, 10000);
    r.expectQuiescent();
  });
}

// Packet::readFrom() is used to restore packets from storage/bridges: feed it
// garbage of every length.
TEST(PoolFaults, PacketReadFromGarbage) {
  FAULT_ISOLATED({
    Prng p(0xABCD);
    uint8_t buf[256];
    for (int n = 0; n < 50000; n++) {
      int len = p.below(256);
      p.fill(buf, len);
      mesh::Packet* pkt = new mesh::Packet();
      if (pkt->readFrom(buf, (uint8_t)len)) {
        EXPECT_LE(pkt->payload_len, MAX_PACKET_PAYLOAD);
        EXPECT_TRUE(mesh::Packet::isValidPathLen(pkt->path_len));
        uint8_t out[MAX_TRANS_UNIT + 1];
        EXPECT_LE(pkt->writeTo(out), MAX_TRANS_UNIT);
      }
      delete pkt;
    }
  });
}

// createAdvert() defaults to app_data = NULL, app_data_len = 0, and copies it
// with memcpy(). memcpy() from NULL is UB even for zero bytes (the compiler may
// assume the pointer is non-null afterwards).
TEST(ApiEdges, CreateAdvertWithoutAppData) {
  FAULT_ISOLATED({
    VirtualClock clock;
    Rig r(clock, 24, 4);
    auto p = r.node->createAdvert(r.node->self_id);
    ASSERT_NE(p, nullptr);
    EXPECT_EQ(p->payload_len, PUB_KEY_SIZE + 4 + SIGNATURE_SIZE);
    r.node->releasePacket(p);
  });
}
