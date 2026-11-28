#pragma once

// Minimal Print/Stream for the fault-injection build (Utils.h and Identity.h
// take Stream& for hex dumps and key (de)serialisation).

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#define DEC 10
#define HEX 16

class Print {
public:
  virtual ~Print() = default;
  virtual size_t write(uint8_t) { return 1; }
  virtual size_t write(const uint8_t* buffer, size_t size) {
    size_t n = 0;
    for (size_t i = 0; i < size; i++) n += write(buffer[i]);
    return n;
  }
  size_t write(const char* str) { return str ? write((const uint8_t*)str, strlen(str)) : 0; }

  size_t print(char c) { return write((uint8_t)c); }
  size_t print(const char* str) { return write(str); }
  size_t print(int, int = DEC) { return 0; }
  size_t print(unsigned int, int = DEC) { return 0; }
  size_t print(long, int = DEC) { return 0; }
  size_t print(unsigned long, int = DEC) { return 0; }
  size_t println() { return write((uint8_t)'\n'); }
  size_t println(const char* str) { return print(str) + println(); }
};

class Stream : public Print {
public:
  virtual int available() { return 0; }
  virtual int read() { return -1; }
  virtual int peek() { return -1; }
  size_t readBytes(uint8_t* buffer, size_t length) {
    size_t i = 0;
    while (i < length) {
      int c = read();
      if (c < 0) break;
      buffer[i++] = (uint8_t)c;
    }
    return i;
  }
  size_t readBytes(char* buffer, size_t length) { return readBytes((uint8_t*)buffer, length); }
};
