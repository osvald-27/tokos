#include "text.h"

#include <stdlib.h>
#include <string.h>

namespace tokos {

uint8_t xor_checksum(const char* s, size_t n) {
  uint8_t v = 0;
  for (size_t i = 0; i < n; i++) v ^= (uint8_t)s[i];
  return v;
}

size_t append_str(char* buf, size_t cap, size_t len, const char* s) {
  if (cap == 0) return 0;
  while (*s && len + 1 < cap) buf[len++] = *s++;
  buf[len] = '\0';
  return len;
}

size_t append_int(char* buf, size_t cap, size_t len, long v) {
  char tmp[12];
  int n = 0;
  bool neg = v < 0;
  unsigned long u = neg ? (unsigned long)(-(v + 1)) + 1UL : (unsigned long)v;
  do {
    tmp[n++] = (char)('0' + (u % 10UL));
    u /= 10UL;
  } while (u > 0 && n < 11);
  if (neg) len = append_str(buf, cap, len, "-");
  while (n > 0 && len + 1 < cap) buf[len++] = tmp[--n];
  if (cap > 0) buf[len] = '\0';
  return len;
}

size_t append_fixed(char* buf, size_t cap, size_t len, float v, uint8_t decimals) {
  if (v != v) return append_str(buf, cap, len, "nan");
  if (decimals > 4) decimals = 4;
  long scale = 1;
  for (uint8_t i = 0; i < decimals; i++) scale *= 10;
  if (v > 1000000.0f) v = 1000000.0f;
  if (v < -1000000.0f) v = -1000000.0f;
  bool neg = v < 0.0f;
  float a = neg ? -v : v;
  long scaled = (long)(a * (float)scale + 0.5f);
  if (neg && scaled != 0) len = append_str(buf, cap, len, "-");
  len = append_int(buf, cap, len, scaled / scale);
  if (decimals > 0) {
    len = append_str(buf, cap, len, ".");
    long frac = scaled % scale;
    long div = scale / 10;
    while (div > 0) {
      char d[2] = {(char)('0' + (frac / div) % 10), '\0'};
      len = append_str(buf, cap, len, d);
      div /= 10;
    }
  }
  return len;
}

bool parse_float(const char* s, float* out) {
  if (!s || !*s) return false;
  if ((s[0] == 'n' || s[0] == 'N') && (s[1] == 'a' || s[1] == 'A') && (s[2] == 'n' || s[2] == 'N') && s[3] == '\0') {
    *out = 0.0f / 0.0f;
    return true;
  }
  char* end = nullptr;
  double d = strtod(s, &end);
  if (end == s || *end != '\0') return false;
  *out = (float)d;
  return true;
}

}  // namespace tokos
