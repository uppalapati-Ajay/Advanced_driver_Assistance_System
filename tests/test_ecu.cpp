// Replays tests/replay.csv (recorded from the JavaScript ECU in a closed-loop
// simulation) through ecu/adas_logic.h and checks every output matches.
// Build: g++ -std=c++11 -O2 -DADAS_REAL=double -I ecu tests/test_ecu.cpp -o /tmp/test_ecu
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cmath>
#include "adas_logic.h"

int main(int argc, char **argv) {
  const char *path = argc > 1 ? argv[1] : "tests/replay.csv";
  const double tol = argc > 2 ? atof(argv[2]) : 1e-9;   /* use ~1e-3 for the float build */
  FILE *f = fopen(path, "r");
  if (!f) { printf("cannot open %s\n", path); return 2; }
  AdasParams P = adasDefaultParams();
  AdasState S; adasReset(&S);
  char line[512];
  long n = 0, bad = 0, runs = 0, modeBad = 0;
  double worst = 0;
  while (fgets(line, sizeof line, f)) {
    if (line[0] == 'R') { adasReset(&S); runs++; continue; }
    int en, ok, tgt, mode, fcw;
    double d, vr, ve, dt, eb, ettc, ed, evr;
    if (sscanf(line, "S %d %d %d %lf %lf %lf %lf %d %lf %lf %lf %lf %d",
               &en, &ok, &tgt, &d, &vr, &ve, &dt, &mode, &eb, &ettc, &ed, &evr, &fcw) != 13) {
      printf("parse error line %ld\n", n); return 2;
    }
    AdasInput in; in.enabled = en; in.ok = ok; in.tgt = tgt;
    in.d = d; in.vr = vr; in.ve = ve; in.dt = dt;
    AdasOutput o = adasStep(&S, &in, &P);
    double e = fmax(fmax(fabs(o.brake - eb), fabs(o.ttc - ettc)), fmax(fabs(o.d - ed), fabs(o.vr - evr)));
    if (e > worst) worst = e;
    if (o.mode != mode) modeBad++;
    if (o.mode != mode || (int)o.fcw != fcw || e > tol) {
      if (bad < 5) printf("MISMATCH line %ld: mode %d vs %d, brake %.6f vs %.6f, ttc %.6f vs %.6f\n",
                          n, o.mode, mode, o.brake, eb, o.ttc, ettc);
      bad++;
    }
    n++;
  }
  fclose(f);
  printf("replayed %ld steps in %ld runs, %ld mismatches (%ld mode), worst error %.3g\n", n, runs, bad, modeBad, worst);
  return bad ? 1 : 0;
}
