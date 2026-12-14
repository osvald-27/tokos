#pragma once
// Small text helpers that work on an AVR (no printf with floats, no heap).
#include <stddef.h>
#include <stdint.h>

namespace tokos {

uint8_t xor_checksum(const char* s, size_t n);

// Each append function writes at buf[len], never past cap-1, always ends with a zero byte,
// and returns the new length.
size_t append_str(char* buf, size_t cap, size_t len, const char* s);
size_t append_int(char* buf, size_t cap, size_t len, long v);
size_t append_fixed(char* buf, size_t cap, size_t len, float v, uint8_t decimals);

// Accepts normal numbers and the word nan. Returns false if the text is not a number.
bool parse_float(const char* s, float* out);

}  // namespace tokos
