#include <gtest/gtest.h>

// StaticPoolPacketManager allocates its pool once and never frees it (on a
// device it lives forever), so process-exit leak reports are noise. Packet
// leaks are what matters, and TrackingPacketManager checks those per test.
extern "C" const char* __asan_default_options() { return "detect_leaks=0"; }

int main(int argc, char** argv) {
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
