// Types used in function signatures of solder_test.ino.
// They live in a header because the Arduino IDE writes its automatic function prototypes near
// the top of the sketch, above any type defined in the .ino itself, and the build then fails
// with "'Stats' does not name a type".
#pragma once
#include <stdint.h>

enum { NSLOT = 4 };

enum State { S_EMPTY, S_LIVE, S_STUCK_LOW, S_STUCK_HIGH, S_QUIET, S_GARBAGE, S_NOCLOCK, S_NODATA };

struct Stats {
  uint32_t n, zeros, ones;   // words read, words == 0x00000000, words == 0xFFFFFFFF
  uint32_t chunks;           // chunks measured
  double   rms_sum;          // sum of the per-chunk RMS of the 24-bit sample (mean removed per
                             // chunk, so the slow DC settling of a mic after power-up is ignored)
  int32_t  first;            // first raw word, printed when the line reads a constant
};
