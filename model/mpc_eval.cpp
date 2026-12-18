// Closed-loop flux-steering engine vs rivals on every condition.
// usage: mpc_eval Ts_us depth tmax_us sub [cond...]
#include "study.hpp"
#include "mpc.hpp"
#include "../hls/src/engine_core.hpp"
#include <cstring>
using namespace volte;

int main(int argc, char** argv) {
    MpcCfg mc;
    mc.Ts = std::atof(argv[1]) * 1e-6; mc.depth = std::atoi(argv[2]);
    mc.tmax = std::atof(argv[3]) * 1e-6; mc.sub = std::atoi(argv[4]);
    mc.hyst = std::getenv("HYST") ? std::atof(std::getenv("HYST")) : 0.0;
    bool perfect = std::getenv("PERFECT") != nullptr;
    std::vector<std::string> conds;
    for (int i = 5; i < argc; ++i) conds.push_back(argv[i]);
    if (conds.empty()) for (auto& c : allConditions()) conds.push_back(c.name);
    StoredTable T; if (!T.build()) { std::fprintf(stderr, "no train matrix\n"); return 1; }
    MotorParams E = engineParams();
    double dt = 0.05e-6;
    std::printf("MPC Ts=%.2fus depth=%d tmax=%.0fus sub=%d hyst=%.0fA perfect=%d\n", mc.Ts * 1e6, mc.depth, mc.tmax * 1e6, mc.sub, mc.hyst, (int)perfect);
    for (auto& cn : conds) {
        Condition cond; for (auto& c : allConditions()) if (c.name == cn) cond = c;
        auto cases = makeCases(cond, 0.0, 777u);
        MotorParams Mt = trueMotor(cond);
        size_t N = cases.size();
        std::vector<Result> rs(N), rt(N), rm(N), roff(N);
        #pragma omp parallel for schedule(dynamic)
        for (long c = 0; c < (long)N; ++c) {
            const Case& k = cases[c];
            double twin = autoWindow(k.w, mc.tmax + mc.Ts);
            SimCfg sc; sc.dt = dt; sc.twin = twin;
            rs[c] = simulateOption(Mt, k.w, k.x0, 0, sc);
            rt[c] = simulateOption(Mt, k.w, k.x0, T.lookup(k), sc);
            double dth = k.meas.theta - k.x0.theta;   // angle error is a fixed offset
            auto meas = [&](const State& s) {
                if (dth == 0) return s;
                double ia[3]; dq_to_abc(s.id, s.iq, s.theta, ia);
                State m = s; m.theta = s.theta + dth; abc_to_dq(ia, m.theta, m.id, m.iq); return m;
            };
            if (std::getenv("HW")) {
                // hardware engine core (double precision here; HLS uses the same code in fixed point)
                const int nsubEnv = std::getenv("NSUB") ? std::atoi(std::getenv("NSUB")) : 2; const int NS = nsubEnv;
                double h = mc.Ts / NS, L = std::getenv("ENG_L") ? std::atof(std::getenv("ENG_L")) * 1e-6 : 0.5 * (E.Ld + E.Lq);
                volte_hw::EngParams<double> P;
                double psi = E.psi1 * (std::getenv("ENG_PSI") ? std::atof(std::getenv("ENG_PSI")) : 1.0);
                P.kL = h / L; P.kLR = h * E.R / L; P.Ich = psi / L; P.ewl = k.w * psi; P.kC = h / E.C;
                P.cr = std::cos(k.w * h); P.sr = std::sin(k.w * h); P.vlim = 900 - mc.vmargin; P.hyst = mc.hyst; P.eps = 0.5;
                auto dec = [&](const State& m, int applied) {
                    double ia[3]; dq_to_abc(m.id, m.iq, m.theta, ia);
                    volte_hw::EngState<double> xs{ia[0], ia[1], ia[2], std::cos(m.theta), std::sin(m.theta), m.vdc};
                    switch (nsubEnv) { case 1: return volte_hw::decide<double, 1>(P, xs, applied);
                        case 4: return volte_hw::decide<double, 4>(P, xs, applied);
                        default: return volte_hw::decide<double, 2>(P, xs, applied); }
                };
                rm[c] = runLoop(Mt, k.w, k.x0, mc.Ts, mc.tmax, dt, twin, meas, dec);
            } else
            rm[c] = runMpc(Mt, perfect ? Mt : E, k.w, k.x0, mc, dt, twin, meas);
        }
        Stats sT, sM;
        double maxV = 0; int worseM = 0;
        for (size_t c = 0; c < N; ++c) {
            double base = rs[c].demag;
            sT.add(base, rt[c].demag, rt[c].demag, rt[c].vmax);
            sM.add(base, rm[c].demag, rm[c].demag, rm[c].vmax);
            maxV = std::max(maxV, rm[c].vmax);
            if (std::getenv("DUMP") && rm[c].demag > base * 1.0001)
                std::printf("   worse: rpm %.0f load %.1f mode %+.0f th %.0f  base %.1f eng %.1f table %.1f\n", cases[c].rpm, cases[c].load, cases[c].mode, cases[c].thetaDeg, base, rm[c].demag, rt[c].demag);
        }
        std::printf("[%s]\n", cn.c_str());
        for (int si = 0; si < 3; ++si) { Stats a; for (size_t c = 0; c < N; ++c) if (cases[c].rpm == SPEEDS[si]) a.add(rs[c].demag, rm[c].demag, rm[c].demag, rm[c].vmax);
            char nm[64]; std::snprintf(nm, 64, "engine @%.0f rpm", SPEEDS[si]); a.print(nm); }
        sT.print("stored table (open loop)");
        sM.print("VOLTE closed-loop engine");
        std::printf("  -> engine harmful current vs table: %.2f %% lower | engine max Vdc %.1f V\n",
                    100 * (sT.sumDemag - sM.sumDemag) / sT.sumDemag, maxV);
        std::fflush(stdout);
    }
}
