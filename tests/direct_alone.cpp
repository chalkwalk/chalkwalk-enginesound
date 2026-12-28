// The fast engine used as another project would use it alone: a table read, one car driving past. (es_direct_alone in CMakeLists.txt: it is
// linked with nothing else of the library.)
#include "es/Direct.h"
#include <cmath>
#include <cstdio>

int main(int argc, char** argv) {
  const auto table = argc > 1 ? es::DirectTable::read(argv[1]) : nullptr;
  if (!table) { std::fprintf(stderr, "usage: es_direct_alone TABLE.esd\n"); return 2; }
  constexpr float fs = 48000.f;
  constexpr int n = 480;
  es::OtherCars cars(fs);
  cars.setTable(0, table);
  es::OtherCarsState st;
  es::OtherCar& c = st.car[0];
  c.y = 3.f; c.rpm = 4000.f; c.load = 0.9f; c.speed = 30.f; c.running = c.on = true;
  float L[n], R[n];
  double far = 0, near = 0;
  for (int i = 0; i < 400; ++i) {  // 4 s: from 60 m behind to 60 m ahead
    c.x = -60.f + 0.3f * float(i);
    cars.write(st);
    cars.process(L, R, n);
    double e = 0;
    for (int k = 0; k < n; ++k) e += double(L[k]) * L[k] + double(R[k]) * R[k];
    if (!std::isfinite(e)) { std::fprintf(stderr, "not finite\n"); return 1; }
    if (i >= 50 && i < 100) far += e;
    if (i >= 175 && i < 225) near += e;
  }
  std::printf("near over far: %.1f dB\n", 10. * std::log10(near / far));
  return near > 10. * far && far > 0. ? 0 : 1;
}
