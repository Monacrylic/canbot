// Host check: firmware gait maths vs canbot_bus.py output (ref47.txt / ref50.txt from test/make_ref.py).
//   g++ -O2 -std=c++17 -I../src gait_check.cpp -o gait_check && ./gait_check ref50.txt 50 && ./gait_check ref47.txt 47
#include <cstdio>
#include <cstring>
#include <cstdlib>
#include "canbot_gait.h"
int main(int argc, char** argv) {
  if (argc < 3) { printf("usage: gait_check <ref.txt> <47|50>\n"); return 2; }
  gait::Geo g;
  if (atoi(argv[2]) == 47) gait::setup(g, gait::KNZ, 85, 85); else gait::setup(g, 40.0, 80, 90);
  FILE* f = fopen(argv[1], "r");
  char name[16]; double ph, w, ref[9]; int d, n = 0; double worst = 0;
  while (fscanf(f, "%15s %lf %lf %d", name, &ph, &w, &d) == 4) {
    for (int i = 0; i < 9; i++) fscanf(f, "%lf", &ref[i]);
    double out[3][3];
    if (!strcmp(name, "ripple")) gait::ripple(g, ph, w, d, out); else gait::level(g, ph, w, d, out);
    for (int i = 0; i < 9; i++) { double e = fabs(out[i / 3][i % 3] - ref[i]); if (e > worst) worst = e; }
    n++;
  }
  printf("%s: %d frames, worst difference %.2e deg -> %s\n", argv[1], n, worst, worst < 1e-6 ? "OK" : "MISMATCH");
  return worst < 1e-6 ? 0 : 1;
}
