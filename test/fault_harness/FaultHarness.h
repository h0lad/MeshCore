#pragma once

// Fault-injection harness for the mesh core.
//
// Everything the core talks to is mocked here, and every mock can be told to
// misbehave:
//   VirtualClock          - settable millis, can start right before a wrap
//   FakeRTC               - settable epoch seconds
//   SeededRNG             - deterministic, or "stuck" on a constant
//   FaultyRadio           - drops/corrupts/truncates/duplicates frames, fails
//                           or hangs transmits, reports bogus SNR/score/airtime
//   TrackingPacketManager - the real StaticPoolPacketManager, plus ownership
//                           tracking (leak / double free / use after free) and
//                           injected allocation failures
//   AmnesicTables         - a MeshTables that forgets everything
//   VirtualAir            - connects several FaultyRadios, with per-link faults
//   TestNode              - a mesh::Mesh with peers and channels, recording
//                           and sanity-checking every callback it gets
//
// The harness never relies on the core behaving: it checks.

#include <gtest/gtest.h>

#include <Mesh.h>
#include <helpers/StaticPoolPacketManager.h>
#include <helpers/SimpleMeshTables.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <deque>
#include <map>
#include <memory>
#include <string>
#include <vector>

namespace fault {

// A literal 0 delay is ambiguous between sendFlood(pkt, delay, size) and
// sendFlood(pkt, transport_codes, delay, size). This constant is not.
constexpr uint32_t kNoDelay = 0;

// ---------------------------------------------------------------------------
// Deterministic PRNG for fault decisions (kept apart from the nodes' RNGs so
// a fault schedule does not change what keys or delays a node picks).
struct Prng {
  uint64_t s;
  explicit Prng(uint64_t seed) : s(seed ? seed : 0x9E3779B97F4A7C15ULL) { }
  uint64_t next() { s ^= s << 13; s ^= s >> 7; s ^= s << 17; return s; }
  uint32_t below(uint32_t n) { return n ? (uint32_t)(next() % n) : 0; }
  bool chance(double p) { return p > 0 && (double)(next() >> 11) * (1.0 / 9007199254740992.0) < p; }
  void fill(uint8_t* d, size_t n) { for (size_t i = 0; i < n; i++) d[i] = (uint8_t)next(); }
};

// ---------------------------------------------------------------------------
class VirtualClock : public mesh::MillisecondClock {
public:
  unsigned long now;
  explicit VirtualClock(unsigned long start = 1000) : now(start) { }
  unsigned long getMillis() override { return now; }
  void advance(unsigned long ms) { now += ms; }
};

class FakeRTC : public mesh::RTCClock {
public:
  uint32_t t = 1700000000;
  uint32_t getCurrentTime() override { return t; }
  void setCurrentTime(uint32_t v) override { t = v; }
};

class SeededRNG : public mesh::RNG {
  Prng _p;
public:
  bool stuck = false;
  uint8_t stuck_value = 0;
  explicit SeededRNG(uint64_t seed) : _p(seed) { }
  void random(uint8_t* dest, size_t sz) override {
    for (size_t i = 0; i < sz; i++) dest[i] = stuck ? stuck_value : (uint8_t)_p.next();
  }
};

// ---------------------------------------------------------------------------
struct RadioFaults {
  // receive path (applied per frame handed to recvRaw)
  double rx_drop = 0;          // frame silently lost
  double rx_bitflip = 0;       // 1..4 random bits flipped
  double rx_truncate = 0;      // frame cut short at a random length
  double rx_junk = 0;          // random bytes appended
  double rx_duplicate = 0;     // same frame delivered again
  bool   rx_overreport_len = false;  // driver bug: returns the frame length even when it was clamped to 'sz'

  // transmit path
  double tx_start_fail = 0;    // startSendRaw() returns false
  bool   tx_never_completes = false;  // isSendComplete() never true (TX IRQ lost)

  // channel / radio state
  bool   channel_busy = false;  // isReceiving() always true (CAD/LBT stuck)
  bool   stuck_not_in_rx = false;

  // metadata the driver reports
  float  snr = 6.0f;
  float  score = 0.5f;
  long   airtime_override = -1;   // >= 0: getEstAirtimeFor() returns this
};

class VirtualAir;

class FaultyRadio : public mesh::Radio {
  VirtualClock* _clock;
  Prng _p;
  std::vector<uint8_t> _tx;
  unsigned long _tx_end = 0;
  bool _sending = false, _delivered = false;

public:
  RadioFaults faults;
  VirtualAir* air = nullptr;
  std::deque<std::vector<uint8_t>> rx_queue;
  std::vector<std::vector<uint8_t>> tx_log;
  uint32_t n_recv_calls = 0, n_tx_started = 0, n_tx_start_failed = 0;

  FaultyRadio(VirtualClock& clock, uint64_t seed) : _clock(&clock), _p(seed) { }

  void inject(const uint8_t* raw, int len) { rx_queue.emplace_back(raw, raw + len); }
  void inject(const std::vector<uint8_t>& raw) { rx_queue.push_back(raw); }

  int recvRaw(uint8_t* bytes, int sz) override {
    n_recv_calls++;
    if (rx_queue.empty()) return 0;
    std::vector<uint8_t> f = std::move(rx_queue.front());
    rx_queue.pop_front();

    if (_p.chance(faults.rx_drop)) return 0;
    if (_p.chance(faults.rx_duplicate)) rx_queue.push_front(f);
    if (!f.empty() && _p.chance(faults.rx_bitflip)) {
      int flips = 1 + _p.below(4);
      while (flips--) f[_p.below(f.size())] ^= (uint8_t)(1u << _p.below(8));
    }
    if (!f.empty() && _p.chance(faults.rx_truncate)) f.resize(_p.below(f.size()));
    if (_p.chance(faults.rx_junk)) {
      size_t extra = 1 + _p.below(64);
      for (size_t i = 0; i < extra; i++) f.push_back((uint8_t)_p.next());
    }
    if (f.empty()) return 0;

    int len = (int)f.size();
    int copy = len > sz ? sz : len;
    memcpy(bytes, f.data(), copy);
    return faults.rx_overreport_len ? len : copy;
  }

  uint32_t getEstAirtimeFor(int len_bytes) override {
    if (faults.airtime_override >= 0) return (uint32_t)faults.airtime_override;
    return 20 + (uint32_t)len_bytes / 2;
  }
  float packetScore(float, int) override { return faults.score; }

  bool startSendRaw(const uint8_t* bytes, int len) override {
    if (_sending) { ADD_FAILURE() << "startSendRaw() while a send is still in flight"; }
    if (len <= 0 || len > MAX_TRANS_UNIT) { ADD_FAILURE() << "startSendRaw() with len=" << len; }
    if (_p.chance(faults.tx_start_fail)) { n_tx_start_failed++; return false; }
    _tx.assign(bytes, bytes + len);
    tx_log.push_back(_tx);
    _sending = true;
    _delivered = false;
    _tx_end = _clock->getMillis() + getEstAirtimeFor(len);
    n_tx_started++;
    return true;
  }
  bool isSendComplete() override;   // needs VirtualAir, defined below
  void onSendFinished() override { _sending = false; }
  bool isInRecvMode() const override { return !_sending && !faults.stuck_not_in_rx; }
  bool isReceiving() override { return faults.channel_busy; }
  float getLastSNR() const override { return faults.snr; }
  float getLastRSSI() const override { return -90.0f; }

  bool isSending() const { return _sending; }
};

// ---------------------------------------------------------------------------
// Ownership tracking on top of the real pool. Every packet is FREE (in the
// pool), HELD (someone has it), or QUEUED (in the outbound/inbound queue).
class TrackingPacketManager : public StaticPoolPacketManager {
  enum State { FREE, HELD, QUEUED_OUT, QUEUED_IN };
  std::map<const mesh::Packet*, State> _state;
  Prng _p;

  void violation(const std::string& what) {
    violations.push_back(what);
    ADD_FAILURE() << "packet pool: " << what;
  }

public:
  const int pool_size;
  double alloc_fail = 0;          // probability that allocNew() pretends the pool is empty
  std::vector<uint32_t> fail_at;  // 1-based allocNew() call numbers that fail
  std::vector<std::string> violations;
  uint32_t n_allocs = 0, n_alloc_injected_failures = 0;

  explicit TrackingPacketManager(int n, uint64_t seed = 1) : StaticPoolPacketManager(n), _p(seed), pool_size(n) {
    std::vector<mesh::Packet*> all;
    while (auto p = StaticPoolPacketManager::allocNew()) all.push_back(p);
    for (auto p : all) { _state[p] = FREE; StaticPoolPacketManager::free(p); }
  }

  mesh::Packet* allocNew() override {
    n_allocs++;
    if (_p.chance(alloc_fail) || std::find(fail_at.begin(), fail_at.end(), n_allocs) != fail_at.end()) {
      n_alloc_injected_failures++;
      return nullptr;
    }
    auto p = StaticPoolPacketManager::allocNew();
    if (p) {
      if (_state[p] != FREE) violation("allocNew() returned a packet that is still in use");
      _state[p] = HELD;
    }
    return p;
  }

  void free(mesh::Packet* p) override {
    if (p == nullptr) return;
    auto it = _state.find(p);
    if (it == _state.end()) { violation("free() of a pointer that never came from this pool"); return; }
    if (it->second == FREE) { violation("double free"); return; }
    if (it->second != HELD) { violation("free() of a packet that is still queued"); return; }
    it->second = FREE;
    StaticPoolPacketManager::free(p);
  }

  void queueOutbound(mesh::Packet* p, uint8_t pri, uint32_t at) override {
    if (p == nullptr) return;
    if (!checkHeld(p, "queueOutbound()")) return;
    int before = getOutboundTotal();
    StaticPoolPacketManager::queueOutbound(p, pri, at);   // may free() it when the queue is full
    if (getOutboundTotal() > before) _state[p] = QUEUED_OUT;
  }
  void queueInbound(mesh::Packet* p, uint32_t at) override {
    if (p == nullptr) return;
    if (!checkHeld(p, "queueInbound()")) return;
    int before = getInboundTotal();
    StaticPoolPacketManager::queueInbound(p, at);
    if (getInboundTotal() > before) _state[p] = QUEUED_IN;
  }
  mesh::Packet* getNextOutbound(uint32_t now) override { return take(StaticPoolPacketManager::getNextOutbound(now), QUEUED_OUT); }
  mesh::Packet* getNextInbound(uint32_t now) override { return take(StaticPoolPacketManager::getNextInbound(now), QUEUED_IN); }
  mesh::Packet* removeOutboundByIdx(int i) override { return take(StaticPoolPacketManager::removeOutboundByIdx(i), QUEUED_OUT); }

  int countHeld() const { return count(HELD); }
  int countQueued() const { return count(QUEUED_OUT) + count(QUEUED_IN); }
  int countFree() const { return count(FREE); }

private:
  bool checkHeld(mesh::Packet* p, const char* op) {
    auto it = _state.find(p);
    if (it == _state.end()) { violation(std::string(op) + " of a foreign pointer"); return false; }
    if (it->second == FREE) { violation(std::string(op) + " of a freed packet (use after free)"); return false; }
    if (it->second != HELD) { violation(std::string(op) + " of a packet that is already queued"); return false; }
    return true;
  }
  mesh::Packet* take(mesh::Packet* p, State expected) {
    if (p) {
      if (_state[p] != expected) violation("queue handed out a packet in the wrong state");
      _state[p] = HELD;
    }
    return p;
  }
  int count(State s) const {
    int n = 0;
    for (auto& kv : _state) if (kv.second == s) n++;
    return n;
  }
};

// A MeshTables that never remembers anything: every packet looks new.
class AmnesicTables : public mesh::MeshTables {
public:
  bool wasSeen(const mesh::Packet*) override { return false; }
  void markSeen(const mesh::Packet*) override { }
  void clear(const mesh::Packet*) override { }
};

// ---------------------------------------------------------------------------
struct LinkFaults {
  double drop = 0, bitflip = 0;
};

class VirtualAir {
  Prng _p;
public:
  std::vector<FaultyRadio*> radios;
  std::map<std::pair<int,int>, LinkFaults> links;   // (from, to) -> faults, absent means no link
  uint64_t n_transmissions = 0;

  explicit VirtualAir(uint64_t seed = 7) : _p(seed) { }

  int add(FaultyRadio& r) { r.air = this; radios.push_back(&r); return (int)radios.size() - 1; }
  void link(int a, int b, LinkFaults f = LinkFaults()) { links[{a, b}] = f; links[{b, a}] = f; }

  void deliver(const FaultyRadio* from, const std::vector<uint8_t>& frame) {
    n_transmissions++;
    int src = -1;
    for (size_t i = 0; i < radios.size(); i++) if (radios[i] == from) src = (int)i;
    for (size_t j = 0; j < radios.size(); j++) {
      auto it = links.find({src, (int)j});
      if (it == links.end()) continue;
      if (_p.chance(it->second.drop)) continue;
      std::vector<uint8_t> f = frame;
      if (_p.chance(it->second.bitflip)) f[_p.below(f.size())] ^= (uint8_t)(1u << _p.below(8));
      radios[j]->inject(f);
    }
  }
};

inline bool FaultyRadio::isSendComplete() {
  if (!_sending) return false;
  if (faults.tx_never_completes) return false;
  if ((long)(_clock->getMillis() - _tx_end) < 0) return false;
  if (!_delivered) {
    _delivered = true;
    if (air) air->deliver(this, _tx);
  }
  return true;
}

// ---------------------------------------------------------------------------
class TestNode : public mesh::Mesh {
public:
  struct Peer { mesh::Identity id; uint8_t secret[PUB_KEY_SIZE]; };

  std::vector<Peer> peers;
  std::vector<mesh::GroupChannel> channels;
  bool repeater = true;
  int matches[8];
  int num_matches = 0;

  // what arrived, so tests can assert on it
  struct DataMsg { uint8_t type; int peer; std::vector<uint8_t> data; };
  std::vector<DataMsg> data_msgs;
  std::vector<uint32_t> acks;
  std::vector<std::vector<uint8_t>> adverts;   // pub keys
  std::vector<std::vector<uint8_t>> group_msgs;
  std::vector<std::vector<uint8_t>> anon_msgs;
  int n_traces = 0, n_paths = 0, n_raw = 0, n_control = 0;

  TestNode(mesh::Radio& radio, mesh::MillisecondClock& ms, mesh::RNG& rng, mesh::RTCClock& rtc,
           mesh::PacketManager& mgr, mesh::MeshTables& tables)
    : mesh::Mesh(radio, ms, rng, rtc, mgr, tables) {
    self_id = mesh::LocalIdentity(&rng);
  }

  void addPeer(const mesh::Identity& id) {
    Peer p;
    p.id = id;
    self_id.calcSharedSecret(p.secret, id);
    peers.push_back(p);
  }
  void addChannel(const uint8_t secret16[16]) {
    mesh::GroupChannel ch;
    memset(ch.secret, 0, sizeof(ch.secret));
    memcpy(ch.secret, secret16, 16);
    mesh::Utils::sha256(ch.hash, PATH_HASH_SIZE, ch.secret, 16);
    channels.push_back(ch);
  }
  const uint8_t* secretFor(const mesh::Identity& id) const {
    for (auto& p : peers) if (p.id.matches(id)) return p.secret;
    return nullptr;
  }

  // expose a few protected bits to the tests
  mesh::DispatcherAction deliver(mesh::Packet* pkt) { return onRecvPacket(pkt); }
  uint16_t errFlags() const { return _err_flags; }
  using mesh::Dispatcher::millisHasNowPassed;

protected:
  bool allowPacketForward(const mesh::Packet*) override { return repeater; }
  uint32_t getRetransmitDelay(const mesh::Packet*) override { return _rng_delay(); }
  uint32_t getDirectRetransmitDelay(const mesh::Packet*) override { return 0; }

  int searchPeersByHash(const uint8_t* hash) override {
    num_matches = 0;
    for (size_t i = 0; i < peers.size() && num_matches < 8; i++)
      if (peers[i].id.isHashMatch(hash)) matches[num_matches++] = (int)i;
    return num_matches;
  }
  void getPeerSharedSecret(uint8_t* dest, int idx) override {
    if (idx < 0 || idx >= num_matches) { ADD_FAILURE() << "getPeerSharedSecret() idx=" << idx; memset(dest, 0, PUB_KEY_SIZE); return; }
    memcpy(dest, peers[matches[idx]].secret, PUB_KEY_SIZE);
  }
  int searchChannelsByHash(const uint8_t* hash, mesh::GroupChannel dest[], int max_matches) override {
    int n = 0;
    for (auto& ch : channels) {
      if (n >= max_matches) break;
      if (ch.hash[0] == hash[0]) dest[n++] = ch;
    }
    return n;
  }

  void onPeerDataRecv(mesh::Packet* pkt, uint8_t type, int sender_idx, const uint8_t*, uint8_t* data, size_t len) override {
    checkPacket(pkt, "onPeerDataRecv");
    EXPECT_LE(len, (size_t)MAX_PACKET_PAYLOAD) << "onPeerDataRecv len";
    EXPECT_GE(sender_idx, 0);
    EXPECT_LT(sender_idx, num_matches);
    if (len > MAX_PACKET_PAYLOAD) len = MAX_PACKET_PAYLOAD;
    int peer = (sender_idx >= 0 && sender_idx < num_matches) ? matches[sender_idx] : -1;
    data_msgs.push_back({type, peer, std::vector<uint8_t>(data, data + len)});
  }
  bool onPeerPathRecv(mesh::Packet* pkt, int, const uint8_t*, uint8_t* path, uint8_t path_len, uint8_t, uint8_t*, uint8_t extra_len) override {
    checkPacket(pkt, "onPeerPathRecv");
    EXPECT_TRUE(mesh::Packet::isValidPathLen(path_len)) << "onPeerPathRecv path_len=" << (int)path_len;
    EXPECT_LE(extra_len, MAX_PACKET_PAYLOAD);
    (void)path;
    n_paths++;
    return true;
  }
  void onAdvertRecv(mesh::Packet* pkt, const mesh::Identity& id, uint32_t, const uint8_t*, size_t app_data_len) override {
    checkPacket(pkt, "onAdvertRecv");
    EXPECT_LE(app_data_len, (size_t)MAX_ADVERT_DATA_SIZE);
    adverts.emplace_back(id.pub_key, id.pub_key + PUB_KEY_SIZE);
  }
  void onAnonDataRecv(mesh::Packet* pkt, const uint8_t*, const mesh::Identity&, uint8_t* data, size_t len) override {
    checkPacket(pkt, "onAnonDataRecv");
    EXPECT_LE(len, (size_t)MAX_PACKET_PAYLOAD);
    if (len > MAX_PACKET_PAYLOAD) len = MAX_PACKET_PAYLOAD;
    anon_msgs.emplace_back(data, data + len);
  }
  void onGroupDataRecv(mesh::Packet* pkt, uint8_t, const mesh::GroupChannel&, uint8_t* data, size_t len) override {
    checkPacket(pkt, "onGroupDataRecv");
    EXPECT_LE(len, (size_t)MAX_PACKET_PAYLOAD);
    if (len > MAX_PACKET_PAYLOAD) len = MAX_PACKET_PAYLOAD;
    group_msgs.emplace_back(data, data + len);
  }
  void onAckRecv(mesh::Packet* pkt, uint32_t crc) override { checkPacket(pkt, "onAckRecv"); acks.push_back(crc); }
  void onTraceRecv(mesh::Packet* pkt, uint32_t, uint32_t, uint8_t, const uint8_t*, const uint8_t*, uint8_t) override {
    checkPacket(pkt, "onTraceRecv");
    n_traces++;
  }
  void onRawDataRecv(mesh::Packet* pkt) override { checkPacket(pkt, "onRawDataRecv"); n_raw++; }
  void onControlDataRecv(mesh::Packet* pkt) override { checkPacket(pkt, "onControlDataRecv"); n_control++; }

private:
  uint32_t _rng_delay() { return getRNG()->nextInt(0, 200); }
  static void checkPacket(const mesh::Packet* pkt, const char* where) {
    EXPECT_LE(pkt->payload_len, MAX_PACKET_PAYLOAD) << where;
    EXPECT_LE(pkt->getPathByteLen(), MAX_PATH_SIZE) << where;
  }
};

// ---------------------------------------------------------------------------
// One self-contained node: its own radio, pool, tables, RNG and RTC, all on a
// shared clock.
struct Rig {
  FaultyRadio radio;
  TrackingPacketManager mgr;
  SimpleMeshTables tables;
  SeededRNG rng;
  FakeRTC rtc;
  std::unique_ptr<TestNode> node;

  Rig(VirtualClock& clock, uint64_t seed, int pool = 16, mesh::MeshTables* tables_override = nullptr)
    : radio(clock, seed * 31 + 1), mgr(pool, seed * 17 + 3), rng(seed) {
    node.reset(new TestNode(radio, clock, rng, rtc, mgr, tables_override ? *tables_override : tables));
    node->begin();
  }

  // An advert with a little app data and a fresh timestamp, so every one
  // hashes differently. (createAdvert() without app data is its own test.)
  mesh::Packet* advert() {
    static const uint8_t app[4] = {0x81, 't', 's', 't'};
    rtc.t++;
    return node->createAdvert(node->self_id, app, sizeof(app));
  }

  // Pool fully back, nothing in flight: no leak, and the dispatcher is idle.
  void expectQuiescent(const char* ctx = "") {
    EXPECT_EQ(mgr.countFree(), mgr.pool_size) << ctx << " held=" << mgr.countHeld() << " queued=" << mgr.countQueued();
    EXPECT_EQ(mgr.getFreeCount(), mgr.pool_size) << ctx;
    EXPECT_TRUE(mgr.violations.empty()) << ctx;
  }
};

// Run every rig's loop for 'ms' of simulated time, 'step' ms at a time.
inline void runFor(VirtualClock& clock, std::vector<Rig*> rigs, unsigned long ms, unsigned long step = 5) {
  for (unsigned long t = 0; t < ms; t += step) {
    clock.advance(step);
    for (auto r : rigs) r->node->loop();
  }
}

inline bool allIdle(std::vector<Rig*> rigs) {
  for (auto r : rigs) {
    if (!r->node->isIdle() || !r->radio.rx_queue.empty() || r->radio.isSending()) return false;
  }
  return true;
}

// Loop until every node is idle with nothing on the air, or the time limit hits.
inline bool runUntilQuiet(VirtualClock& clock, std::vector<Rig*> rigs, unsigned long limit_ms, unsigned long step = 5) {
  for (unsigned long t = 0; t < limit_ms; t += step) {
    clock.advance(step);
    for (auto r : rigs) r->node->loop();
    if (allIdle(rigs)) return true;
  }
  return false;
}

// Encode a packet the way the Dispatcher puts it on air.
inline std::vector<uint8_t> wire(const mesh::Packet& p) {
  uint8_t raw[MAX_TRANS_UNIT + 8];
  int len = p.writeTo(raw);
  return std::vector<uint8_t>(raw, raw + len);
}

}  // namespace fault
