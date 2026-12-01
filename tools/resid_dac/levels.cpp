// reSID's output level for every $D418 byte under c64cast's Mahoney 8-bit DAC setup, for
// tools/resid_dac_calibration.py. Built against reSID 0.16 in build/resid (GPL, fetched by
// `make resid`, never committed); this file is ours (MIT).
//
//   levels 6581|8580   ->  256 lines "code level", level relative to code $00, in units of full scale
//
// The setup is c64cast's (_enable_mahoney_env): all three voices held at DC (pulse + TEST + GATE,
// AD $0F, SR $FF), cutoff $FFFF, voices 1+2 through the filter, resonance 0. Each code is measured
// against $00 just before it, as c64cast's slot ring does. The external filter is off: it is the
// C64's AC coupling, which would decay the DC level being measured.
#include "sid.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>

using namespace reSID;

static const int SETTLE = 200000;  // cycles for the envelopes to reach sustain
static const int SLOT = 4000;      // cycles per measurement; the mean of the second half is used

static double level(SID &sid, int cycles) {
  double acc = 0;
  int n = 0;
  for (int i = 0; i < cycles; i++) {
    sid.clock();
    if (i >= cycles / 2) {
      acc += sid.output();
      n++;
    }
  }
  return acc / n;
}

int main(int argc, char **argv) {
  if (argc != 2 || (strcmp(argv[1], "6581") && strcmp(argv[1], "8580"))) {
    fprintf(stderr, "usage: %s 6581|8580\n", argv[0]);
    return 2;
  }
  SID sid;
  sid.set_chip_model(strcmp(argv[1], "8580") ? MOS6581 : MOS8580);
  sid.enable_external_filter(false);
  sid.reset();
  for (int v = 0; v < 3; v++) {
    sid.write(v * 7 + 5, 0x0F);  // AD
    sid.write(v * 7 + 6, 0xFF);  // SR
    sid.write(v * 7 + 4, 0x49);  // pulse + TEST + GATE
  }
  sid.write(0x15, 0xFF);
  sid.write(0x16, 0xFF);
  sid.write(0x17, 0x03);
  sid.write(0x18, 0x00);
  level(sid, SETTLE);
  for (int code = 0; code < 256; code++) {
    sid.write(0x18, 0x00);
    double zero = level(sid, SLOT);
    sid.write(0x18, code);
    double l = level(sid, SLOT);
    printf("%d %.6f\n", code, (l - zero) / 32768.0);
  }
  return 0;
}
