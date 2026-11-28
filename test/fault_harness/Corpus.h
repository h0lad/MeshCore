#pragma once

// A corpus of well-formed frames, built by a real sender node (real keys,
// real encryption and signatures), all addressed to or routed through a
// receiver node. Fault tests start from these and break them.

#include "FaultHarness.h"

#include <fcntl.h>
#include <sys/wait.h>
#include <unistd.h>

namespace fault {

struct Frame {
  std::string name;
  std::vector<uint8_t> bytes;
};

// Two nodes that know each other and share a channel.
struct Pair {
  VirtualClock clock;
  Rig a, b;
  uint8_t channel_secret[16];

  explicit Pair(uint64_t seed = 1, int pool = 16, unsigned long start_millis = 1000)
    : clock(start_millis), a(clock, seed * 2 + 1, pool), b(clock, seed * 2 + 2, pool) {
    a.node->addPeer(b.node->self_id);
    b.node->addPeer(a.node->self_id);
    for (int i = 0; i < 16; i++) channel_secret[i] = (uint8_t)(0xA0 + i);
    a.node->addChannel(channel_secret);
    b.node->addChannel(channel_secret);
  }
};

// Give a freshly created packet a route, then serialise and release it.
inline std::vector<uint8_t> finish(Rig& sender, mesh::Packet* p, uint8_t route_type,
                                   const std::vector<uint8_t>& path = {}, uint8_t hash_size = 1) {
  EXPECT_NE(p, nullptr);
  if (p == nullptr) return {};
  p->header = (p->header & ~PH_ROUTE_MASK) | route_type;
  uint8_t hops = (uint8_t)(path.size() / hash_size);
  p->setPathHashSizeAndCount(hash_size, hops);
  if (!path.empty()) memcpy(p->path, path.data(), path.size());
  if (p->hasTransportCodes()) { p->transport_codes[0] = 0x1234; p->transport_codes[1] = 0x5678; }
  auto bytes = wire(*p);
  sender.node->releasePacket(p);
  return bytes;
}

inline std::vector<Frame> buildCorpus(Pair& pr) {
  TestNode& A = *pr.a.node;
  TestNode& B = *pr.b.node;
  const uint8_t* sAB = A.secretFor(B.self_id);
  uint8_t b_hash = B.self_id.pub_key[0];
  uint8_t text[40];
  for (int i = 0; i < (int)sizeof(text); i++) text[i] = (uint8_t)('a' + i % 26);
  std::vector<Frame> c;

  uint8_t app[12] = {0x81, 'n', 'o', 'd', 'e', '-', 'a', 0, 0, 0, 0, 0};
  c.push_back({"advert/flood", finish(pr.a, A.createAdvert(A.self_id, app, sizeof(app)), ROUTE_TYPE_FLOOD, {0x33, 0x44})});
  c.push_back({"txt/flood", finish(pr.a, A.createDatagram(PAYLOAD_TYPE_TXT_MSG, B.self_id, sAB, text, sizeof(text)), ROUTE_TYPE_FLOOD, {0x55})});
  c.push_back({"txt/direct-final", finish(pr.a, A.createDatagram(PAYLOAD_TYPE_TXT_MSG, B.self_id, sAB, text, 9), ROUTE_TYPE_DIRECT)});
  c.push_back({"req/direct-via-b", finish(pr.a, A.createDatagram(PAYLOAD_TYPE_REQ, B.self_id, sAB, text, 20), ROUTE_TYPE_DIRECT, {b_hash, 0x77})});
  c.push_back({"txt/transport-flood", finish(pr.a, A.createDatagram(PAYLOAD_TYPE_TXT_MSG, B.self_id, sAB, text, 12), ROUTE_TYPE_TRANSPORT_FLOOD, {0x66})});

  uint8_t rpath[] = {0x11, 0x22, 0x33};
  c.push_back({"path/flood", finish(pr.a, A.createPathReturn(B.self_id, sAB, rpath, 3, 0, nullptr, 0), ROUTE_TYPE_FLOOD, {0x10})});
  uint8_t rpath2[] = {0x11, 0x12, 0x21, 0x22};
  uint8_t extra[] = {1, 2, 3, 4, 5};
  c.push_back({"path/flood-2byte", finish(pr.a, A.createPathReturn(B.self_id, sAB, rpath2, (1 << 6) | 2, 3, extra, sizeof(extra)), ROUTE_TYPE_FLOOD, {0x10, 0x20}, 2)});

  c.push_back({"ack/flood", finish(pr.a, A.createAck(0xDEADBEEF), ROUTE_TYPE_FLOOD, {0x10})});
  c.push_back({"ack/direct-via-b", finish(pr.a, A.createAck(0xCAFEF00D), ROUTE_TYPE_DIRECT, {b_hash, 0x99})});
  c.push_back({"multiack/direct-via-b", finish(pr.a, A.createMultiAck(0x0BADF00D, 1), ROUTE_TYPE_DIRECT, {b_hash, 0x99})});
  c.push_back({"multiack/flood", finish(pr.a, A.createMultiAck(0x0BADCAFE, 0), ROUTE_TYPE_FLOOD)});

  c.push_back({"anon/flood", finish(pr.a, A.createAnonDatagram(PAYLOAD_TYPE_ANON_REQ, A.self_id, B.self_id, sAB, text, 16), ROUTE_TYPE_FLOOD)});
  mesh::GroupChannel ch = A.channels[0];
  c.push_back({"grp/flood", finish(pr.a, A.createGroupDatagram(PAYLOAD_TYPE_GRP_TXT, ch, text, 30), ROUTE_TYPE_FLOOD, {0x42, 0x43, 0x44})});

  {  // TRACE whose next hop is B: B appends its SNR and forwards
    mesh::Packet* t = A.createTrace(0x1111, 0x2222, 0);
    t->payload[t->payload_len++] = b_hash;
    t->payload[t->payload_len++] = 0x5A;
    c.push_back({"trace/forward", finish(pr.a, t, ROUTE_TYPE_DIRECT)});
  }
  {  // TRACE that has collected every SNR: B is the end of the path
    mesh::Packet* t = A.createTrace(0x3333, 0x4444, 0);
    t->payload[t->payload_len++] = 0x5A;
    auto bytes = finish(pr.a, t, ROUTE_TYPE_DIRECT);
    bytes[1] = 1;               // path_len: one SNR collected...
    bytes.insert(bytes.begin() + 2, 0x10);   // ...and here it is
    c.push_back({"trace/end", bytes});
  }

  uint8_t ctl[] = {0x81, 1, 2, 3, 4};
  c.push_back({"control/zero-hop", finish(pr.a, A.createControlData(ctl, sizeof(ctl)), ROUTE_TYPE_DIRECT)});
  uint8_t raw[] = {9, 8, 7, 6, 5, 4, 3, 2, 1};
  c.push_back({"raw/direct", finish(pr.a, A.createRawData(raw, sizeof(raw)), ROUTE_TYPE_DIRECT)});
  return c;
}

}  // namespace fault

namespace fault {

// Run 'body' in a forked child, so a sanitizer abort or a crash fails just
// this test (with the report shown) instead of killing the whole run. The
// child's stderr - sanitizer reports, plus a copy of its gtest failures - is
// piped back and attached to one failure in the parent. (gtest's own death
// tests would do this too, but their "[  DEATH   ]" output lines break the
// PlatformIO test runner's parser.)
template <class F>
void runIsolated(F body, const char* file, int line) {
  fflush(stdout);
  fflush(stderr);
  int fds[2];
  if (pipe(fds) != 0) { ADD_FAILURE_AT(file, line) << "pipe() failed"; return; }
  pid_t pid = fork();
  if (pid < 0) { ADD_FAILURE_AT(file, line) << "fork() failed"; return; }
  if (pid == 0) {
    close(fds[0]);
    dup2(fds[1], 2);
    int devnull = open("/dev/null", O_WRONLY);
    if (devnull >= 0) dup2(devnull, 1);   // gtest's own printing in the child would duplicate results
    body();
    const ::testing::TestResult* r = ::testing::UnitTest::GetInstance()->current_test_info()->result();
    bool failed = false;
    for (int i = 0; i < r->total_part_count(); i++) {
      const ::testing::TestPartResult& p = r->GetTestPartResult(i);
      if (!p.failed()) continue;
      failed = true;
      fprintf(stderr, "%s:%d: %s\n", p.file_name() ? p.file_name() : "?", p.line_number(), p.message());
    }
    fflush(stderr);
    _exit(failed ? 3 : 0);
  }
  close(fds[1]);
  std::string out;
  char buf[4096];
  ssize_t n;
  while ((n = read(fds[0], buf, sizeof(buf))) > 0) out.append(buf, (size_t)n);
  close(fds[0]);
  int status = 0;
  waitpid(pid, &status, 0);
  if (WIFEXITED(status) && WEXITSTATUS(status) == 0) return;
  if (WIFSIGNALED(status)) {
    ADD_FAILURE_AT(file, line) << "scenario killed by signal " << WTERMSIG(status) << "\n" << out;
  } else if (WEXITSTATUS(status) == 3) {
    ADD_FAILURE_AT(file, line) << "scenario failed:\n" << out;
  } else {
    ADD_FAILURE_AT(file, line) << "scenario crashed (exit " << WEXITSTATUS(status) << "):\n" << out;
  }
}

}  // namespace fault

// Usage, as a statement:  FAULT_ISOLATED({ ...test body... })
#define FAULT_ISOLATED(...) ::fault::runIsolated([&]() __VA_ARGS__, __FILE__, __LINE__)
