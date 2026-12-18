// Stage-1 sanity + convergence check of the reference model.
#include "motor.hpp"
#include <cstdio>
#include <chrono>
using namespace volte;

int main() {
    MotorParams m = referenceParams();
    double speeds[3] = {30000, 45000, 60000};
    for (double rpm : speeds) {
        double w = rpm2w(rpm, m.p);
        double Tmax = maxTorque(m, w);
        OpPoint op = operatingPoint(m, w, Tmax);
        std::printf("rpm %6.0f  w=%8.0f  Tmax=%6.1f Nm  P=%6.1f kW  id=%7.1f iq=%7.1f  LL-emf-peak=%6.0f V\n",
                    rpm, w, Tmax, Tmax * w / m.p / 1e3, op.id, op.iq, std::sqrt(3.0) * w * m.psi1);
    }
    // short-now vs all-off at 60k, full braking, theta=0
    double w = rpm2w(60000, m.p);
    double T = maxTorque(m, w);
    for (double sgn : {+1.0, -1.0}) {
        OpPoint op = operatingPoint(m, w, sgn * T);
        for (double th0 : {0.0, 1.0, 2.0, 3.0, 4.0, 5.0}) {
            State x{op.id, op.iq, th0, m.Vdc0};
            SimCfg c;
            Result rs = simulateOption(m, w, x, 0, c);            // short now
            Result ro = simulate(m, w, x, [](double) { return Gates{{0, 2, 2}}; }, 300e-6, c.dt);
            std::printf("T=%+6.1f th=%.1f  short-now: demag=%7.1f ipk=%7.1f vmax=%6.1f | all-off: demag=%7.1f vmax=%7.1f\n",
                        sgn * T, th0, rs.demag, rs.ipk, rs.vmax, ro.demag, ro.vmax);
        }
    }
    // convergence: dt halving on a few random options
    std::printf("\nconvergence (demag, dt=0.1/0.05/0.025 us):\n");
    OpPoint op = operatingPoint(m, w, -T);
    State x{op.id, op.iq, 2.0, m.Vdc0};
    int opts[5] = {0, 1234, 4000, 6560, 2222};
    for (int o : opts) {
        double d[3]; int i = 0;
        for (double dt : {0.1e-6, 0.05e-6, 0.025e-6}) { SimCfg c; c.dt = dt; d[i++] = simulateOption(m, w, x, o, c).demag; }
        std::printf("opt %4d: %8.2f %8.2f %8.2f  rel(0.05 vs 0.025)=%.4f%%\n", o, d[0], d[1], d[2], 100 * std::fabs(d[1] - d[2]) / d[2]);
    }
    auto t0 = std::chrono::steady_clock::now();
    SimCfg c; for (int o = 0; o < 200; ++o) simulateOption(m, w, x, o * 30, c);
    double s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    std::printf("\n%.3f ms per option simulation\n", s / 200 * 1e3);
}
