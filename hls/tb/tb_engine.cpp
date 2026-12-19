// C-simulation / co-simulation testbench for volte_engine.
// argv[1] = "full"  : closed-loop test on the detailed virtual motor (432 cases x 3 runs: nominal,
//                      unusual_currents, and L_minus20 with the engine NOT told), robust engine
//                      (nmod 3, margin J/1024), fixed point vs the double reference decideRobust;
//                      writes golden vectors.
// argv[1] = "quick" : 200 random states, both fault types, nmod 1 and 3, decisions compared
//                      (used for co-simulation).
// argv[2] = output directory for golden vectors (optional)
#include "../src/volte_engine.h"
#include "../../model/cases.hpp"
#include "../../model/mpc.hpp"
#include <cstdio>
#include <cstring>
#include <random>
#include <string>

using namespace volte;

struct HwParams { volte_hw::EngParams<double> P; };

static volte_hw::EngParams<double> makeParams(double w, double Ts) {
    MotorParams E = engineParams();
    const double L = 38e-6, h = Ts / VOLTE_NSUB, psi = E.psi1;
    volte_hw::EngParams<double> P;
    P.kL = h / L; P.kLR = h * E.R / L; P.Ich = psi / L; P.ewl = w * psi; P.kC = h / E.C;
    P.cr = std::cos(w * h); P.sr = std::sin(w * h); P.vlim = 870.0; P.hyst = 1.0; P.eps = 0.5;
    return P;
}

// robust models: inductance x0.8 and magnet flux x0.9 around the engine's nominal values
static volte_hw::RobustParams<double> makeRobust(const volte_hw::EngParams<double>& P, int nmod) {
    volte_hw::RobustParams<double> R; R.nmod = nmod;
    R.Ich1 = P.Ich / 0.8; R.aL = 1 / 0.8;
    R.Ich2 = P.Ich * 0.9; R.kd2 = P.kL * (0.9 * P.ewl - P.ewl);
    return R;
}

static int callHw(const volte_hw::EngParams<double>& P, const volte_hw::RobustParams<double>& R,
                  const volte_hw::EngState<double>& x, int applied, double* j) {
    ap_uint<5> nx; val_t jb;
    volte_engine(val_t(x.ia), val_t(x.ib), val_t(x.ic), coef_t(x.c), coef_t(x.s), val_t(x.vdc), ap_uint<5>(applied),
                 gain_t(P.kL), gain_t(P.kLR), val_t(P.Ich), val_t(P.ewl), gain_t(P.kC), coef_t(P.cr), coef_t(P.sr),
                 val_t(P.vlim), val_t(P.hyst), ap_uint<1>(P.fault), ap_uint<4>(P.relShift),
                 ap_uint<2>(R.nmod), val_t(R.Ich1), coef_t(R.aL), val_t(R.Ich2), val_t(R.kd2), &nx, &jb);
    if (j) *j = jb.to_double();
    return (int)nx;
}

static volte_hw::EngState<double> toEng(const State& m) {
    double ia[3]; dq_to_abc(m.id, m.iq, m.theta, ia);
    return volte_hw::EngState<double>{ia[0], ia[1], ia[2], std::cos(m.theta), std::sin(m.theta), m.vdc};
}

int main(int argc, char** argv) {
    std::string mode = argc > 1 ? argv[1] : "full";
    std::string outdir = argc > 2 ? argv[2] : "";
    const double Ts = 1e-6, dt = 0.05e-6, tmax = 100e-6;
    int fails = 0;

    if (mode == "quick") {
        std::mt19937 rng(42);
        std::uniform_real_distribution<double> U(-1, 1);
        int agree = 0, n = 200; double maxJerr = 0;
        for (int t = 0; t < n; ++t) {
            double w = rpm2w(30000 + 15000 * (t % 3), 4);
            auto P = makeParams(w, Ts);
            P.fault = t % 2;
            P.relShift = (t / 2) % 2 ? 10 : 0;
            auto R = makeRobust(P, (t / 4) % 2 ? 3 : 1);
            double th = U(rng) * PI, id = -400 + 400 * U(rng), iq = 500 * U(rng);
            State m{id, iq, th, 800 + 60 * U(rng)};
            auto x = toEng(m);
            int app = t % volte_hw::numStates(P.fault);
            double jd, jh;
            int d = volte_hw::decideRobust<double, VOLTE_NSUB>(P, R, x, app, &jd);
            int h = callHw(P, R, x, app, &jh);
            if (d == h) ++agree;
            maxJerr = std::max(maxJerr, std::fabs(jd - jh));
        }
        std::printf("quick: decisions agree %d/%d, max |J_fixed - J_double| = %.3f A\n", agree, n, maxJerr);
        return (agree >= n * 0.97 && maxJerr < 5.0) ? 0 : 1;
    }

    FILE* gv = nullptr;
    if (!outdir.empty()) {
        gv = std::fopen((outdir + "/golden_vectors.csv").c_str(), "w");
        if (gv) std::fprintf(gv, "ia,ib,ic,c,s,vdc,applied,kL,kLR,Ich,ewl,kC,cr,sr,vlim,hyst,relsh,nmod,Ich1,aL,Ich2,kd2,next_state,jbest\n");
    }
    for (const char* cn : {"nominal", "unusual_currents", "L_minus20"}) {
        Condition cond; for (auto& c : allConditions()) if (c.name == cn) cond = c;
        auto cases = makeCases(cond, 0.0, 777u);
        MotorParams Mt = trueMotor(cond);
        double sumCutD = 0, sumCutH = 0; long dec = 0, agree = 0; int worseH = 0; double maxWorseH = 0, vmaxH = 0;
        double maxJerr = 0;
        for (size_t c = 0; c < cases.size(); ++c) {
            const Case& k = cases[c];
            auto P = makeParams(k.w, Ts);   // nominal values: the engine is not told about L_minus20
            P.relShift = 10;
            auto R = makeRobust(P, 3);
            double twin = autoWindow(k.w, tmax + Ts);
            SimCfg sc; sc.dt = dt; sc.twin = twin;
            Result rs = simulateOption(Mt, k.w, k.x0, 0, sc);
            auto meas = [](const State& s) { return s; };
            auto decD = [&](const State& m, int app) { return volte_hw::decideRobust<double, VOLTE_NSUB>(P, R, toEng(m), app); };
            auto decH = [&](const State& m, int app) {
                auto x = toEng(m);
                double jh, jd;
                int h = callHw(P, R, x, app, &jh);
                int d = volte_hw::decideRobust<double, VOLTE_NSUB>(P, R, x, app, &jd);
                ++dec; if (h == d) ++agree;
                maxJerr = std::max(maxJerr, std::fabs(jh - jd));
                if (gv && (dec % 50 == 0))
                    std::fprintf(gv, "%.6f,%.6f,%.6f,%.8f,%.8f,%.4f,%d,%.10e,%.10e,%.6f,%.6f,%.10e,%.10f,%.10f,%.2f,%.2f,%d,%d,%.6f,%.8f,%.6f,%.6f,%d,%.4f\n",
                                 x.ia, x.ib, x.ic, x.c, x.s, x.vdc, app, P.kL, P.kLR, P.Ich, P.ewl, P.kC, P.cr, P.sr, P.vlim, P.hyst,
                                 P.relShift, R.nmod, R.Ich1, R.aL, R.Ich2, R.kd2, h, jh);
                return h;
            };
            Result rd = runLoop(Mt, k.w, k.x0, Ts, tmax, dt, twin, meas, decD);
            Result rh = runLoop(Mt, k.w, k.x0, Ts, tmax, dt, twin, meas, decH);
            sumCutD += (rs.demag - rd.demag) / rs.demag;
            sumCutH += (rs.demag - rh.demag) / rs.demag;
            if (rh.demag > rs.demag * 1.0001) { ++worseH; maxWorseH = std::max(maxWorseH, (rh.demag - rs.demag) / rs.demag); }
            vmaxH = std::max(vmaxH, rh.vmax);
        }
        double n = cases.size();
        double cutD = 100 * sumCutD / n, cutH = 100 * sumCutH / n;
        std::printf("[%s] double engine cut %.2f %% | fixed-point engine cut %.2f %% | decision agreement %.2f %% (%ld) | max J err %.2f A | worse-than-short %d (max %.2f %%) | Vmax %.1f V\n",
                    cn, cutD, cutH, 100.0 * agree / dec, dec, maxJerr, worseH, 100 * maxWorseH, vmaxH);
        if (cutH < cutD - 0.5 || vmaxH > 900 || maxWorseH > 0.02) ++fails;
    }
    if (gv) std::fclose(gv);
    std::printf(fails ? "TB FAIL\n" : "TB PASS\n");
    return fails;
}
