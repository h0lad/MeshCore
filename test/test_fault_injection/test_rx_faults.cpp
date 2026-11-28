// Receive-path faults: whatever arrives over the air, the core must not read
// or write out of bounds, hit UB, leak packets, or wedge.

#include "Corpus.h"

using namespace fault;

namespace {

// Feed one frame to B and let the mesh settle.
void deliverAndSettle(Pair& pr, const std::vector<uint8_t>& bytes) {
  pr.b.radio.inject(bytes);
  runUntilQuiet(pr.clock, {&pr.b}, 5000);
}

}  // namespace

// Baseline: the clean corpus reaches B and triggers the expected handler.
// If this fails, the harness is wrong, not the core.
TEST(RxFaults, CleanCorpusIsUnderstood) {
  Pair pr;
  auto corpus = buildCorpus(pr);
  TestNode& B = *pr.b.node;
  for (auto& f : corpus) deliverAndSettle(pr, f.bytes);

  EXPECT_EQ(B.adverts.size(), 1u);
  EXPECT_EQ(B.data_msgs.size(), 3u);   // txt flood, txt direct, txt transport-flood (req via B is only forwarded)
  EXPECT_EQ(B.n_paths, 2);
  EXPECT_EQ(B.anon_msgs.size(), 1u);
  EXPECT_EQ(B.group_msgs.size(), 1u);
  EXPECT_EQ(B.n_traces, 1);
  EXPECT_EQ(B.n_control, 1);
  EXPECT_EQ(B.n_raw, 1);
  EXPECT_EQ(B.acks.size(), 3u);        // ack flood, early ack on the direct one, multipart ack flood
  EXPECT_GE(pr.b.radio.tx_log.size(), 4u);   // forwarded: req, ack, multiack, trace (+ floods, path returns)
  pr.b.expectQuiescent();
}

// Every prefix of every frame.
TEST(RxFaults, TruncationSweep) {
  FAULT_ISOLATED({
    Pair pr;
    auto corpus = buildCorpus(pr);
    for (auto& f : corpus) {
      for (size_t len = 0; len < f.bytes.size(); len++) {
        deliverAndSettle(pr, std::vector<uint8_t>(f.bytes.begin(), f.bytes.begin() + len));
      }
    }
    pr.b.expectQuiescent();
  });
}

// Every single-bit flip of every frame (adverts sampled: each one costs an
// Ed25519 verify).
TEST(RxFaults, SingleBitFlipSweep) {
  FAULT_ISOLATED({
    Pair pr;
    auto corpus = buildCorpus(pr);
    for (auto& f : corpus) {
      size_t bits = f.bytes.size() * 8;
      size_t stride = f.name.rfind("advert", 0) == 0 ? 7 : 1;
      for (size_t bit = 0; bit < bits; bit += stride) {
        auto m = f.bytes;
        m[bit / 8] ^= (uint8_t)(1u << (bit % 8));
        deliverAndSettle(pr, m);
      }
    }
    pr.b.expectQuiescent();
  });
}

// Fully random frames, biased towards headers the parser will accept so the
// fuzz gets past the first byte.
TEST(RxFaults, RandomFrames) {
  FAULT_ISOLATED({
    Pair pr;
    Prng p(0xF00D);
    for (int n = 0; n < 6000; n++) {
      std::vector<uint8_t> f(p.below(MAX_TRANS_UNIT + 1));
      p.fill(f.data(), f.size());
      if (!f.empty()) f[0] &= 0x3F;                    // payload version 1 only
      if (f.size() > 1 && p.chance(0.7)) f[1] &= 0x3F;  // mostly 1-byte path hashes
      pr.b.radio.inject(f);
      if (n % 8 == 0) runUntilQuiet(pr.clock, {&pr.b}, 5000);
    }
    runUntilQuiet(pr.clock, {&pr.b}, 60000);
    pr.b.expectQuiescent();
  });
}

// Structured mutations of valid frames: byte overwrites, inserts, deletes,
// length-field games, and splices of two frames.
TEST(RxFaults, CorpusMutations) {
  FAULT_ISOLATED({
    Pair pr;
    auto corpus = buildCorpus(pr);
    Prng p(0xBEEF);
    for (int n = 0; n < 8000; n++) {
      auto m = corpus[p.below(corpus.size())].bytes;
      int ops = 1 + p.below(3);
      while (ops-- && !m.empty()) {
        switch (p.below(6)) {
          case 0: m[p.below(m.size())] = (uint8_t)p.next(); break;
          case 1: m.insert(m.begin() + p.below(m.size() + 1), (uint8_t)p.next()); break;
          case 2: m.erase(m.begin() + p.below(m.size())); break;
          case 3: if (m.size() > 1) m[1] = (uint8_t)p.next(); break;   // path_len byte
          case 4: m.resize(p.below(MAX_TRANS_UNIT + 1), (uint8_t)p.next()); break;
          case 5: {
            auto& o = corpus[p.below(corpus.size())].bytes;
            size_t cut = p.below(m.size());
            m.resize(cut);
            m.insert(m.end(), o.begin() + p.below(o.size()), o.end());
            break;
          }
        }
      }
      if (m.size() > MAX_TRANS_UNIT) m.resize(MAX_TRANS_UNIT);
      pr.b.radio.inject(m);
      if (n % 8 == 0) runUntilQuiet(pr.clock, {&pr.b}, 5000);
    }
    runUntilQuiet(pr.clock, {&pr.b}, 60000);
    pr.b.expectQuiescent();
  });
}

// Radio-level faults on a stream of valid traffic.
TEST(RxFaults, LossyCorruptingDuplicatingRadio) {
  FAULT_ISOLATED({
    Pair pr;
    auto corpus = buildCorpus(pr);
    auto& f = pr.b.radio.faults;
    f.rx_drop = 0.1; f.rx_bitflip = 0.2; f.rx_truncate = 0.1; f.rx_junk = 0.1; f.rx_duplicate = 0.2;
    for (int round = 0; round < 40; round++) {
      for (auto& fr : corpus) pr.b.radio.inject(fr.bytes);
      runUntilQuiet(pr.clock, {&pr.b}, 20000);
    }
    pr.b.expectQuiescent();
  });
}

// A frame longer than the MTU: the driver clamps the copy to 'sz' but still
// reports the full length (a plausible driver bug). The core must never read
// past the buffer it handed to recvRaw().
TEST(RxFaults, DriverOverreportsLength) {
  FAULT_ISOLATED({
    Pair pr;
    auto corpus = buildCorpus(pr);
    pr.b.radio.faults.rx_overreport_len = true;
    for (auto& fr : corpus) {
      auto big = fr.bytes;
      big.resize(MAX_TRANS_UNIT + 40, 0xEE);
      deliverAndSettle(pr, big);
    }
    pr.b.expectQuiescent();
  });
}

// A TRACE whose next-hop hash is cut short: 8-byte hashes (flags & 3 == 3),
// but only 4 bytes left in the payload. The hop check must not complete the
// match from whatever sits in the buffer after payload_len.
TEST(RxFaults, TraceTruncatedHopHashIsNotMatched) {
  FAULT_ISOLATED({
    Pair pr(1, 1);   // pool of one: the same Packet is reused, so stale bytes sit right behind payload_len
    const uint8_t* k = pr.b.node->self_id.pub_key;

    // leaves B's public key bytes 0..15 at payload[9..24]
    std::vector<uint8_t> raw = {ROUTE_TYPE_DIRECT | (PAYLOAD_TYPE_RAW_CUSTOM << PH_TYPE_SHIFT), 0};
    raw.insert(raw.end(), 9, 0);
    raw.insert(raw.end(), k, k + 16);
    deliverAndSettle(pr, raw);

    // tag, auth, flags=3, then only the first 4 of B's 8 hash bytes
    std::vector<uint8_t> tr = {ROUTE_TYPE_DIRECT | (PAYLOAD_TYPE_TRACE << PH_TYPE_SHIFT), 0,
                               1, 0, 0, 0, 2, 0, 0, 0, 3};
    tr.insert(tr.end(), k, k + 4);
    size_t tx_before = pr.b.radio.tx_log.size();
    deliverAndSettle(pr, tr);
    EXPECT_EQ(pr.b.radio.tx_log.size(), tx_before) << "TRACE forwarded on a 4-of-8-byte hash match";
    pr.b.expectQuiescent();
  });
}

// A 1-byte-hash flood arriving with 63 hops. The hop count is a 6-bit field:
// appending a 64th hash would spill into the hash-size bits and relaunch the
// flood as "2-byte hashes, 0 hops". Default repeater prefs (flood_max = 64)
// do not stop it, so the core has to.
TEST(RxFaults, FloodAtHopLimitIsNotResurrected) {
  FAULT_ISOLATED({
    Pair pr;
    std::vector<uint8_t> path(63, 0x77);
    auto f = finish(pr.a, pr.a.node->createAck(0x51515151), ROUTE_TYPE_FLOOD, path);
    deliverAndSettle(pr, f);
    for (auto& tx : pr.b.radio.tx_log) {
      mesh::Packet p;
      ASSERT_TRUE(p.readFrom(tx.data(), (uint8_t)tx.size()));
      EXPECT_EQ(p.getPathHashSize(), 1) << "forwarded with path_len=0x" << std::hex << (int)p.path_len;
    }
    EXPECT_TRUE(pr.b.radio.tx_log.empty()) << "flood forwarded past the hop limit";
  });
}

// Same 6-bit limit for TRACE: with 63 SNRs collected, a 64th cannot be encoded.
TEST(RxFaults, TraceAtHopLimitIsNotExtended) {
  FAULT_ISOLATED({
    Pair pr;
    std::vector<uint8_t> tr = {ROUTE_TYPE_DIRECT | (PAYLOAD_TYPE_TRACE << PH_TYPE_SHIFT), 63};
    tr.insert(tr.end(), 63, 0x10);                      // 63 SNRs so far
    const uint8_t hdr[9] = {5, 0, 0, 0, 6, 0, 0, 0, 0}; // tag, auth, flags (1-byte hashes)
    tr.insert(tr.end(), hdr, hdr + 9);
    tr.insert(tr.end(), 63, 0x77);                      // 63 hops done...
    tr.push_back(pr.b.node->self_id.pub_key[0]);        // ...and B is the 64th
    deliverAndSettle(pr, tr);
    for (auto& tx : pr.b.radio.tx_log) {
      mesh::Packet p;
      ASSERT_TRUE(p.readFrom(tx.data(), (uint8_t)tx.size()));
      EXPECT_EQ(p.getPathHashSize(), 1) << "TRACE forwarded with path_len=0x" << std::hex << (int)p.path_len;
    }
  });
}

// ...but a TRACE that has done all 63 hops and is back home must still be
// delivered.
TEST(RxFaults, TraceEndingAtHopLimitIsStillDelivered) {
  FAULT_ISOLATED({
    Pair pr;
    std::vector<uint8_t> tr = {ROUTE_TYPE_DIRECT | (PAYLOAD_TYPE_TRACE << PH_TYPE_SHIFT), 63};
    tr.insert(tr.end(), 63, 0x10);                      // 63 SNRs
    const uint8_t hdr[9] = {7, 0, 0, 0, 8, 0, 0, 0, 0};
    tr.insert(tr.end(), hdr, hdr + 9);
    tr.insert(tr.end(), 63, 0x77);                      // 63 hops, all done
    deliverAndSettle(pr, tr);
    EXPECT_EQ(pr.b.node->n_traces, 1);
  });
}

// Out-of-range SNR / score values from the driver.
class ExtremeRadioMetadata : public ::testing::TestWithParam<std::pair<float, float>> { };

TEST_P(ExtremeRadioMetadata, FloodAndDirectFrames) {
  FAULT_ISOLATED({
    Pair pr;
    auto corpus = buildCorpus(pr);
    pr.b.radio.faults.snr = GetParam().first;
    pr.b.radio.faults.score = GetParam().second;
    for (auto& fr : corpus) deliverAndSettle(pr, fr.bytes);
    runUntilQuiet(pr.clock, {&pr.b}, 60000);   // a NaN / huge score saturates to the 32 s max rx delay
    pr.b.expectQuiescent();
  });
}

INSTANTIATE_TEST_SUITE_P(RxFaults, ExtremeRadioMetadata, ::testing::Values(
    std::make_pair(31.75f, 1.0f),          // in range: baseline
    std::make_pair(-32.0f, 0.0f),          // in range: baseline
    std::make_pair(100.0f, 0.5f),          // SNR * 4 does not fit int8_t
    std::make_pair(-100.0f, 0.5f),
    std::make_pair(NAN, 0.5f),
    std::make_pair(6.0f, NAN),             // score NaN -> rx delay NaN
    std::make_pair(6.0f, -20.0f),          // score far below 0 -> huge rx delay
    std::make_pair(INFINITY, -INFINITY)));
