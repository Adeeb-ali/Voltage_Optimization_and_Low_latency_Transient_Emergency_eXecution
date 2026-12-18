// Check the trig-free virtual-motor port (hls/src/vmotor_core.hpp) against motor.hpp.
#include "motor.hpp"
#include "../hls/src/vmotor_core.hpp"
#include <cstdio>
using namespace volte;

template <class T>
volte_vm::VmParams<T> vmp(const MotorParams& m, double w, double dt) {
    volte_vm::VmParams<T> p;
    p.psi1 = m.psi1; p.psi5 = m.psi5; p.Ld = m.Ld; p.Lq = m.Lq; p.R = m.R; p.satK = m.satK;
    p.invSatI2 = 1.0 / (m.satI * m.satI); p.Rimb = m.Rimb; p.C = m.C; p.vdrop = m.vdrop; p.w = w;
    p.cw = std::cos(w * dt); p.sw = std::sin(w * dt); p.dt = dt;
    return p;
}

int main() {
    MotorParams m = referenceParams();
    double dt = 0.1e-6;
    double worst[2] = {0, 0};
    for (double rpm : {30000.0, 60000.0}) for (double T : {+1.0, -1.0}) for (double th : {0.3, 2.0, 4.4}) for (int opt : {0, 1234, 4000, 6560, 2222, 5555}) {
        double w = rpm2w(rpm, m.p);
        OpPoint op = operatingPoint(m, w, T * maxTorque(m, w));
        State x{op.id, op.iq, th, m.Vdc0};
        SimCfg sc; sc.dt = dt; sc.twin = 300e-6;
        Result ref = simulateOption(m, w, x, opt, sc);
        auto runT = [&](auto zero) {
            using T_ = decltype(zero);
            auto p = vmp<T_>(m, w, dt);
            volte_vm::VmState<T_> v{(T_)op.id, (T_)op.iq, (T_)std::cos(th), (T_)std::sin(th), (T_)m.Vdc0};
            double pk = std::max(0.0, -op.id), vm = m.Vdc0;
            int n = (int)std::lround(300e-6 / dt);
            for (int i = 0; i < n; ++i) {
                double t = i * dt; int j = (int)(t / 5e-6);
                Gates g = j < NSEG ? stateGates(optSeg(opt, j)) : ASC;
                int gg[3] = {g.leg[0], g.leg[1], g.leg[2]};
                volte_vm::step(p, v, gg);
                pk = std::max(pk, -(double)v.id); vm = std::max(vm, (double)v.vdc);
            }
            return std::make_pair(pk, vm);
        };
        auto rd = runT(0.0); auto rf = runT(0.0f);
        double ed = std::fabs(rd.first - ref.demag) / ref.demag, ef = std::fabs(rf.first - ref.demag) / ref.demag;
        worst[0] = std::max(worst[0], ed); worst[1] = std::max(worst[1], ef);
    }
    std::printf("virtual-motor port vs reference: max peak error double %.4f %%, float %.4f %%\n", 100 * worst[0], 100 * worst[1]);
}
