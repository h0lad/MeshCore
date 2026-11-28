// Multi-node simulations on a faulty shared channel. These check properties
// that only show up between nodes: floods terminate, duplicates are absorbed,
// pools drain, and every node goes idle once the faults stop.

#include "Corpus.h"

#include <set>

using namespace fault;

namespace {

struct Sim {
  VirtualClock clock;
  VirtualAir air;
  std::vector<std::unique_ptr<Rig>> rigs;
  uint8_t channel_secret[16];

  Sim(int n, uint64_t seed, int pool = 16, mesh::MeshTables* tables = nullptr) : clock(1000), air(seed) {
    for (int i = 0; i < n; i++) {
      rigs.emplace_back(new Rig(clock, seed * 100 + i, pool, tables));
      air.add(rigs.back()->radio);
    }
    for (int i = 0; i < 16; i++) channel_secret[i] = (uint8_t)(seed + i);
    for (auto& a : rigs) {
      for (auto& b : rigs) if (a != b) a->node->addPeer(b->node->self_id);
      a->node->addChannel(channel_secret);
    }
  }
  std::vector<Rig*> all() {
    std::vector<Rig*> v;
    for (auto& r : rigs) v.push_back(r.get());
    return v;
  }
  TestNode& node(int i) { return *rigs[i]->node; }
  void line(LinkFaults f = LinkFaults()) { for (int i = 0; i + 1 < (int)rigs.size(); i++) air.link(i, i + 1, f); }
  void expectAllQuiescent() {
    for (size_t i = 0; i < rigs.size(); i++) rigs[i]->expectQuiescent(("node " + std::to_string(i)).c_str());
  }
};

void sendText(Sim& s, int from, int to, uint32_t tag) {
  TestNode& A = s.node(from);
  TestNode& B = s.node(to);
  uint8_t msg[16];
  memcpy(msg, &tag, 4);
  memset(msg + 4, 'x', sizeof(msg) - 4);
  auto p = A.createDatagram(PAYLOAD_TYPE_TXT_MSG, B.self_id, A.secretFor(B.self_id), msg, sizeof(msg));
  if (p) A.sendFlood(p);
}

}  // namespace

// A five-node line with lossy, bit-flipping links. Messages may be lost, but
// none may be delivered twice, and the line must drain completely.
TEST(MeshSim, LossyLineDeliversAtMostOnce) {
  FAULT_ISOLATED({
    Sim s(5, 41);
    s.line({0.15, 0.05});
    for (uint32_t m = 0; m < 30; m++) {
      sendText(s, 0, 4, 0x1000 + m);
      runFor(s.clock, s.all(), 1500);
    }
    EXPECT_TRUE(runUntilQuiet(s.clock, s.all(), 600000));
    std::set<uint32_t> seen;
    for (auto& d : s.node(4).data_msgs) {
      uint32_t tag;
      memcpy(&tag, d.data.data(), 4);
      EXPECT_TRUE(seen.insert(tag).second) << "message " << std::hex << tag << " delivered twice";
    }
    EXPECT_GT(seen.size(), 5u) << "nothing got through: the harness, not the core, is likely broken";
    s.expectAllQuiescent();
  });
}

// Repeaters that remember nothing, on a ring (so every flood comes back
// around). Only the path-length limit stops forwarding, and the flood must
// still die out, with bounded airtime.
TEST(MeshSim, FloodTerminatesWithoutDuplicateSuppression) {
  FAULT_ISOLATED({
    AmnesicTables amnesic;
    Sim s(4, 42, 16, &amnesic);
    s.line();
    s.air.link(3, 0);
    sendText(s, 0, 2, 0xF100D);
    EXPECT_TRUE(runUntilQuiet(s.clock, s.all(), 3600000)) << "flood still going after an hour";
    EXPECT_LT(s.air.n_transmissions, 50000u);
    EXPECT_GE(s.node(2).data_msgs.size(), 1u);
    s.expectAllQuiescent();
  });
}

// Two repeaters with the same identity (e.g. a cloned flash image, or a stuck
// RNG at key generation). Packets addressed to that identity's hash are
// claimed by both. Must not loop or leak.
TEST(MeshSim, DuplicateIdentities) {
  FAULT_ISOLATED({
    Sim s(4, 43);
    s.node(2).self_id = s.node(1).self_id;
    s.line();
    s.air.link(0, 2);   // both clones hear node 0
    for (uint32_t m = 0; m < 10; m++) {
      sendText(s, 0, 3, 0x2000 + m);
      s.rigs[0]->rtc.t++;
      s.node(0).sendFlood(s.rigs[0]->advert());
      // direct packet whose next hop is the shared identity
      uint8_t hop[2] = {s.node(1).self_id.pub_key[0], s.node(3).self_id.pub_key[0]};
      auto ack = s.node(0).createAck(0x3000 + m);
      if (ack) s.node(0).sendDirect(ack, hop, 2);
      runFor(s.clock, s.all(), 2000);
    }
    EXPECT_TRUE(runUntilQuiet(s.clock, s.all(), 600000));
    s.expectAllQuiescent();
  });
}

// Everything at once: random topology, every radio and pool fault switched on
// at a low rate, and random traffic of every packet type. Then the faults stop
// and every node must drain to idle with its pool intact.
//
// Rates are kept plausible on purpose. Corrupted frames that still reach the
// core are rare on LoRa (the PHY CRC catches nearly all of them), and the
// offered load stays below what the channel carries. Past that point the
// 160-entry seen-table is overrun: repeaters forget floods before the last
// copies arrive and re-forward them, and only the hop limit ends the storm
// (tens of minutes at full channel load in this 6-node sim). That is an
// overload property, not a fault-handling one, so it is not asserted here.
class Chaos : public ::testing::TestWithParam<int> { };

TEST_P(Chaos, AllFaultsAllTraffic) {
  FAULT_ISOLATED({
    const uint64_t seed = 1000 + GetParam();
    Prng p(seed);
    const int n = 6;
    Sim s(n, seed, 12);
    for (int i = 0; i < n; i++)
      for (int j = i + 1; j < n; j++)
        if (j == i + 1 || p.chance(0.3)) s.air.link(i, j, {p.chance(0.5) ? 0.1 : 0.0, p.chance(0.5) ? 0.002 : 0.0});

    for (auto& r : s.rigs) {
      auto& f = r->radio.faults;
      f.rx_drop = 0.05; f.rx_bitflip = 0.002; f.rx_truncate = 0.01; f.rx_junk = 0.01; f.rx_duplicate = 0.05;
      f.tx_start_fail = 0.05;
      f.snr = (float)((int)p.below(60) - 30);
      f.score = (float)p.below(100) / 100.0f;
      r->mgr.alloc_fail = 0.05;
    }

    for (int tick = 0; tick < 200; tick++) {
      int a = p.below(n), b = (a + 1 + p.below(n - 1)) % n;
      TestNode& A = s.node(a);
      TestNode& B = s.node(b);
      const uint8_t* sec = A.secretFor(B.self_id);
      uint8_t data[64];
      p.fill(data, sizeof(data));
      uint8_t len = 1 + p.below(sizeof(data));
      uint8_t hops[4] = {B.self_id.pub_key[0], (uint8_t)p.next(), (uint8_t)p.next(), (uint8_t)p.next()};
      s.rigs[a]->rtc.t++;
      mesh::Packet* pkt = nullptr;
      switch (p.below(11)) {
        case 0: if ((pkt = A.createAdvert(A.self_id, data, p.below(MAX_ADVERT_DATA_SIZE + 1)))) A.sendFlood(pkt); break;
        case 1: if ((pkt = A.createDatagram(PAYLOAD_TYPE_TXT_MSG, B.self_id, sec, data, len))) A.sendFlood(pkt, kNoDelay, 1 + p.below(3)); break;
        case 2: if ((pkt = A.createDatagram(PAYLOAD_TYPE_REQ, B.self_id, sec, data, len))) A.sendDirect(pkt, hops, 1 + p.below(4)); break;
        case 3: if ((pkt = A.createPathReturn(B.self_id, sec, hops, 1 + p.below(4), 0, nullptr, 0))) A.sendFlood(pkt); break;
        case 4: if ((pkt = A.createAck(p.next()))) A.sendFlood(pkt); break;
        case 5: if ((pkt = A.createMultiAck(p.next(), p.below(3)))) A.sendDirect(pkt, hops, 1 + p.below(4)); break;
        case 6: if ((pkt = A.createAnonDatagram(PAYLOAD_TYPE_ANON_REQ, A.self_id, B.self_id, sec, data, len))) A.sendFlood(pkt); break;
        case 7: if ((pkt = A.createGroupDatagram(PAYLOAD_TYPE_GRP_TXT, A.channels[0], data, len))) A.sendFlood(pkt); break;
        case 8: if ((pkt = A.createTrace(p.next(), p.next(), 0))) A.sendDirect(pkt, hops, 1 + p.below(4)); break;
        case 9: if ((pkt = A.createRawData(data, len))) A.sendZeroHop(pkt); break;
        case 10: { data[0] |= 0x80; if ((pkt = A.createControlData(data, len))) A.sendZeroHop(pkt); break; }
      }
      runFor(s.clock, s.all(), 500 + p.below(2500));
    }

    for (auto& r : s.rigs) { r->radio.faults = RadioFaults(); r->mgr.alloc_fail = 0; }
    for (auto& l : s.air.links) l.second = LinkFaults();
    bool settled = runUntilQuiet(s.clock, s.all(), 1800000);
    EXPECT_TRUE(settled) << "mesh did not settle";
    if (!settled) {   // what is still on the air?
      for (size_t i = 0; i < s.rigs.size(); i++) {
        auto& log = s.rigs[i]->radio.tx_log;
        std::map<std::string, int> kinds;
        for (size_t k = log.size() > 200 ? log.size() - 200 : 0; k < log.size(); k++) {
          mesh::Packet pk;
          char key[64] = "unparseable";
          if (pk.readFrom(log[k].data(), (uint8_t)log[k].size()))
            snprintf(key, sizeof(key), "type=%d route=%d hops=%d", pk.getPayloadType(), pk.getRouteType(), pk.getPathHashCount());
          kinds[key]++;
        }
        for (auto& kv : kinds) ADD_FAILURE() << "node " << i << " last TX: " << kv.first << " x" << kv.second;
      }
    }
    s.expectAllQuiescent();
  });
}

INSTANTIATE_TEST_SUITE_P(MeshSim, Chaos, ::testing::Range(0, 12));
