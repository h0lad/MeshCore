#pragma once

// Minimal Arduino shim for the fault-injection build. Only the rweather Crypto
// library's RNG.cpp includes it. The mesh core itself does not need Arduino.

#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include "Stream.h"

inline unsigned long millis() { return 0; }
inline unsigned long micros() { return 0; }
inline void delay(unsigned long) { }
