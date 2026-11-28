#pragma once

// A repeater with the forwarding policy of examples/simple_repeater (MyMesh)
// and its default prefs. That example cannot be built natively (it needs the
// board, the radio driver and a filesystem), so its routing-relevant overrides
// are mirrored here: allowPacketForward() with isLooped(), getRetransmitDelay(),
// getDirectRetransmitDelay(), calcRxDelay(), getAirtimeBudgetFactor() and
// getExtraAckTransmitCount(). Keep them in sync with the example.
//
// Not mirrored: region / transport-code scoping (all floods are treated as
// un-scoped and allowed) and the repeater's own client handling.

#include "FaultHarness.h"

#include <helpers/RoutingPolicy.h>

namespace fault {

struct RepeaterPrefs {   // simple_repeater defaults
  bool disable_fwd = false;
  uint8_t flood_max = 64;
  uint8_t flood_max_unscoped = 64;
  uint8_t flood_max_advert = 8;
  uint8_t loop_detect = 1;              // 0 off, 1 minimal, 2 moderate, 3 strict
  float airtime_factor = 1.0f;          // 9 = 10% duty cycle, as used on EU 10% sub-bands
  float rx_delay_base = 0.0f;           // off
  float tx_delay_factor = 0.5f;
  float direct_tx_delay_factor = 0.3f;
  uint8_t multi_acks = 0;
  unsigned long duty_cycle_window_ms = 3600000;   // Dispatcher default (tests may shorten it)
};

class RepeaterNode : public TestNode {
public:
  RepeaterPrefs prefs;

  RepeaterNode(mesh::Radio& radio, mesh::MillisecondClock& ms, mesh::RNG& rng, mesh::RTCClock& rtc,
               mesh::PacketManager& mgr, mesh::MeshTables& tables, const RepeaterPrefs& p)
    : TestNode(radio, ms, rng, rtc, mgr, tables), prefs(p) { }

  static Rig::NodeFactory factory(const RepeaterPrefs& p) {
    return [p](mesh::Radio& r, mesh::MillisecondClock& ms, mesh::RNG& rng, mesh::RTCClock& rtc,
               mesh::PacketManager& mgr, mesh::MeshTables& t) -> TestNode* {
      return new RepeaterNode(r, ms, rng, rtc, mgr, t, p);
    };
  }

protected:
  bool allowPacketForward(const mesh::Packet* packet) override {
    if (prefs.disable_fwd) return false;
    if (packet->isRouteFlood()
        && mesh::isFloodHopLimitExceeded(packet, prefs.flood_max, prefs.flood_max_unscoped, prefs.flood_max_advert)) {
      return false;
    }
    if (packet->isRouteFlood() && prefs.loop_detect != 0) {
      static const uint8_t max_loop_minimal[] =  { 0, 4, 2, 1 };
      static const uint8_t max_loop_moderate[] = { 0, 2, 1, 1 };
      static const uint8_t max_loop_strict[] =   { 0, 1, 1, 1 };
      const uint8_t* maximums = prefs.loop_detect == 1 ? max_loop_minimal
                              : prefs.loop_detect == 2 ? max_loop_moderate : max_loop_strict;
      if (isLooped(packet, maximums)) return false;
    }
    return true;
  }

  uint32_t getRetransmitDelay(const mesh::Packet* packet) override {
    uint32_t t = (_radio->getEstAirtimeFor(packet->getPathByteLen() + packet->payload_len + 2) * prefs.tx_delay_factor);
    return getRNG()->nextInt(0, 5*t + 1);
  }
  uint32_t getDirectRetransmitDelay(const mesh::Packet* packet) override {
    uint32_t t = (_radio->getEstAirtimeFor(packet->getPathByteLen() + packet->payload_len + 2) * prefs.direct_tx_delay_factor);
    return getRNG()->nextInt(0, 5*t + 1);
  }
  int calcRxDelay(float score, uint32_t air_time) const override {
    if (prefs.rx_delay_base <= 0.0f) return 0;
    return (int)((pow(prefs.rx_delay_base, 0.85f - score) - 1.0) * air_time);
  }
  float getAirtimeBudgetFactor() const override { return prefs.airtime_factor; }
  unsigned long getDutyCycleWindowMs() const override { return prefs.duty_cycle_window_ms; }
  uint8_t getExtraAckTransmitCount() const override { return prefs.multi_acks; }

private:
  bool isLooped(const mesh::Packet* packet, const uint8_t max_counters[]) {
    uint8_t hash_size = packet->getPathHashSize();
    uint8_t hash_count = packet->getPathHashCount();
    uint8_t n = 0;
    const uint8_t* path = packet->path;
    while (hash_count > 0) {
      if (self_id.isHashMatch(path, hash_size)) n++;
      hash_count--;
      path += hash_size;
    }
    return n >= max_counters[hash_size];
  }
};

// A line of nodes on a realistic channel: [0] the source, [1..k] repeaters,
// [k+1] the destination. Each node hears only its neighbours. LoRa airtime
// at SF8 / 62.5 kHz / 4:5 unless told otherwise.
struct Chain {
  VirtualClock clock;
  VirtualAir air;
  std::vector<std::unique_ptr<Rig>> rigs;
  const int k;

  Chain(int repeaters, uint64_t seed, const RepeaterPrefs& rp = RepeaterPrefs(), int sf = 8)
    : clock(1000), air(seed), k(repeaters) {
    air.realistic = true;
    for (int i = 0; i < k + 2; i++) {
      bool is_rep = i >= 1 && i <= k;
      rigs.emplace_back(new Rig(clock, seed * 100 + i, is_rep ? 32 : 16, nullptr,
                                is_rep ? RepeaterNode::factory(rp) : Rig::NodeFactory()));
      rigs.back()->radio.faults.lora_sf = sf;
      if (!is_rep) rigs.back()->node->repeater = false;
      air.add(rigs.back()->radio);
    }
    for (int i = 0; i + 1 < k + 2; i++) air.link(i, i + 1);
    src().addPeer(dst().self_id);
    dst().addPeer(src().self_id);
  }

  TestNode& src() { return *rigs[0]->node; }
  TestNode& dst() { return *rigs[k + 1]->node; }   // not back(): tests may add more nodes
  Rig& rig(int i) { return *rigs[i]; }
  std::vector<Rig*> all() {
    std::vector<Rig*> v;
    for (auto& r : rigs) v.push_back(r.get());
    return v;
  }
  // 1-byte hop hashes of the repeaters, source -> destination, and back
  std::vector<uint8_t> pathToDst() {
    std::vector<uint8_t> p;
    for (int i = 1; i <= k; i++) p.push_back(rigs[i]->node->self_id.pub_key[0]);
    return p;
  }
  std::vector<uint8_t> pathToSrc() {
    auto p = pathToDst();
    std::reverse(p.begin(), p.end());
    return p;
  }
  void expectAllQuiescent() {
    for (size_t i = 0; i < rigs.size(); i++) rigs[i]->expectQuiescent(("node " + std::to_string(i)).c_str());
  }
};

// How many times a radio sent the ACK 'crc', as a plain ACK or as a multipart ACK.
inline int countAckTx(const FaultyRadio& radio, uint32_t crc) {
  int n = 0;
  for (auto& f : radio.tx_log) {
    mesh::Packet p;
    if (!p.readFrom(f.data(), (uint8_t)f.size())) continue;
    if (p.getPayloadType() == PAYLOAD_TYPE_ACK && p.payload_len >= 4 && memcmp(p.payload, &crc, 4) == 0) n++;
    if (p.getPayloadType() == PAYLOAD_TYPE_MULTIPART && p.payload_len >= 5
        && (p.payload[0] & 0x0F) == PAYLOAD_TYPE_ACK && memcmp(&p.payload[1], &crc, 4) == 0) n++;
  }
  return n;
}

}  // namespace fault
