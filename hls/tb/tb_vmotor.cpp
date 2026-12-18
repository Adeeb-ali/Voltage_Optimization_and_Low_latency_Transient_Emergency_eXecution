// C-simulation testbench for volte_vmotor (virtual motor + fault injector),
// closed-loop with volte_engine_axis serviced in-line.
//  A: open loop (short now / table pattern) vs the double-precision reference model
//  B: closed loop on chip models vs the double-precision study loop
//  C: replay mode - bit-exact engine decisions; writes golden replay vectors for the board
#include "../src/engine_hw.hpp"
#include "../../model/cases.hpp"
#include "../../model/mpc.hpp"
#include <cstdio>
#include <random>
#include <vector>

using namespace volte;

void volte_vmotor(hls::stream<st_pkt_t>&, hls::stream<dec_pkt_t>&, ap_uint<32>*,
                  float, float, float, float, float, float, float, float, float, float, float, float, float, float,
                  float, float, float, float, float, int, int, int, int, int, int, int, int,
                  int, float, float, float, float, int, float, int, int,
                  float*, float*, float*, int*);
void volte_engine_axis(hls::stream<st_pkt_t>&, hls::stream<dec_pkt_t>&, gain_t, gain_t, val_t, val_t, gain_t,
                       coef_t, coef_t, val_t, val_t, ap_uint<1>, ap_uint<4>);

static volte_hw::EngParams<double> gP;
void tb_engine_service(hls::stream<st_pkt_t>& st, hls::stream<dec_pkt_t>& dec) {
    volte_engine_axis(st, dec, gain_t(gP.kL), gain_t(gP.kLR), val_t(gP.Ich), val_t(gP.ewl), gain_t(gP.kC),
                      coef_t(gP.cr), coef_t(gP.sr), val_t(gP.vlim), val_t(gP.hyst), ap_uint<1>(gP.fault), ap_uint<4>(gP.relShift));
}

static volte_hw::EngParams<double> makeParams(double w, double Ts) {
    MotorParams E = engineParams();
    const double L = 38e-6, h = Ts / VOLTE_NSUB, psi = E.psi1;
    volte_hw::EngParams<double> P;
    P.kL = h / L; P.kLR = h * E.R / L; P.Ich = psi / L; P.ewl = w * psi; P.kC = h / E.C;
    P.cr = std::cos(w * h); P.sr = std::sin(w * h); P.vlim = 870.0; P.hyst = 1.0; P.eps = 0.5;
    return P;
}

struct VmOut { float pk, vmax, ipk; int ndec; };
static std::vector<ap_uint<32>> gmem(8192);

static VmOut runVm(const MotorParams& m, double w, const State& x0, int mode, int opt, int nsteps, int nvec = 0, int fault = 0) {
    hls::stream<st_pkt_t> st; hls::stream<dec_pkt_t> dec;
    const double dt = 0.1e-6;
    VmOut o;
    volte_vmotor(st, dec, gmem.data(), m.psi1, m.psi5, m.Ld, m.Lq, m.R, m.satK, 1.0 / (m.satI * m.satI), m.Rimb, m.C,
                 m.vdrop, w, std::cos(w * dt), std::sin(w * dt), dt, x0.id, x0.iq, std::cos(x0.theta),
                 std::sin(x0.theta), x0.vdc, mode, opt, 10, 100, nsteps, 50, nvec, 1,
                 fault, 1.0f, 0.0f, 1.0f, 0.0f, 0, 0.0f, 1, 0, &o.pk, &o.vmax, &o.ipk, &o.ndec);
    return o;
}

int main(int argc, char** argv) {
    int fails = 0;
    const double Ts = 1e-6, dt = 0.1e-6, tmax = 100e-6;
    Condition nom; auto cases = makeCases(nom, 0.0, 777u);
    MotorParams M = trueMotor(nom);
    // A: open loop
    double worstA = 0;
    for (size_t c = 0; c < cases.size(); c += 37) {
        const Case& k = cases[c];
        for (int opt : {0, 5740, 2460}) {
            double twin = autoWindow(k.w, tmax + Ts);
            SimCfg sc; sc.dt = dt; sc.twin = twin;
            Result r = simulateOption(M, k.w, k.x0, opt, sc);
            VmOut o = runVm(M, k.w, k.x0, 1, opt, (int)std::lround(twin / dt));
            worstA = std::max(worstA, std::fabs(o.pk - r.demag) / r.demag);
        }
    }
    std::printf("A open loop: max peak error vs reference %.3f %%\n", 100 * worstA);
    if (worstA > 0.02) ++fails;
    // B: closed loop (every 4th case to keep C-sim short)
    double sumS = 0, sumD = 0, sumH = 0; int n = 0, worse = 0; float vmx = 0; int nd = 0;
    for (size_t c = 0; c < cases.size(); c += 4) {
        const Case& k = cases[c];
        gP = makeParams(k.w, Ts);
        double twin = autoWindow(k.w, tmax + Ts);
        int nsteps = (int)std::lround(twin / dt);
        VmOut s0 = runVm(M, k.w, k.x0, 1, 0, nsteps);
        VmOut o = runVm(M, k.w, k.x0, 0, 0, nsteps);
        auto decD = [&](const State& m, int app) {
            double ia[3]; dq_to_abc(m.id, m.iq, m.theta, ia);
            volte_hw::EngState<double> xs{ia[0], ia[1], ia[2], std::cos(m.theta), std::sin(m.theta), m.vdc};
            return volte_hw::decide<double, VOLTE_NSUB>(gP, xs, app);
        };
        Result rd = runLoop(M, k.w, k.x0, Ts, tmax, 0.05e-6, twin, [](const State& s) { return s; }, decD);
        SimCfg sc; sc.dt = 0.05e-6; sc.twin = twin;
        Result rs = simulateOption(M, k.w, k.x0, 0, sc);
        sumS += 0; sumD += (rs.demag - rd.demag) / rs.demag; sumH += (s0.pk - o.pk) / s0.pk; ++n;
        if (o.pk > s0.pk * 1.0001f) ++worse;
        vmx = std::max(vmx, o.vmax); nd = o.ndec;
    }
    double cutD = 100 * sumD / n, cutH = 100 * sumH / n;
    std::printf("B closed loop (%d cases): on-chip models cut %.2f %% | double study cut %.2f %% | worse-than-short %d | Vmax %.1f V | decisions/case %d\n",
                n, cutH, cutD, worse, vmx, nd);
    if (std::fabs(cutH - cutD) > 1.0 || vmx > 900) ++fails;
    // D: top switch stuck OFF, closed loop on chip models vs the double-precision engine on the
    //    reference motor (every 8th case)
    {
        double sH = 0, sD = 0; int nD = 0, worseD = 0; float vD = 0;
        for (size_t c = 0; c < cases.size(); c += 8) {
            const Case& k = cases[c];
            gP = makeParams(k.w, Ts); gP.fault = 1;
            double twin = autoWindow(k.w, tmax + Ts);
            int nsteps = (int)std::lround(twin / dt);
            VmOut s0 = runVm(M, k.w, k.x0, 1, 0, nsteps, 0, 1);
            VmOut o = runVm(M, k.w, k.x0, 0, 0, nsteps, 0, 1);
            auto gates = [](int st) { int a, b, cc; volte_hw::legsOf(1, st, a, b, cc); return Gates{{(uint8_t)a, (uint8_t)b, (uint8_t)cc}}; };
            State x = k.x0; double pkD = std::max(0.0, -x.id), pkS = pkD;
            State xs = k.x0;
            int applied = 0, next = 0, n = (int)std::lround(twin / 0.05e-6);
            for (int i = 0; i < n; ++i) {
                if (i % 20 == 0) {
                    applied = next;
                    if (i * 0.05e-6 < tmax) {
                        double ia[3]; dq_to_abc(x.id, x.iq, x.theta, ia);
                        volte_hw::EngState<double> e{ia[0], ia[1], ia[2], std::cos(x.theta), std::sin(x.theta), x.vdc};
                        next = volte_hw::decide<double, VOLTE_NSUB>(gP, e, applied);
                    } else next = 0;
                }
                step(M, k.w, x, gates(applied), 0.05e-6); pkD = std::max(pkD, -x.id);
                step(M, k.w, xs, gates(0), 0.05e-6); pkS = std::max(pkS, -xs.id);
            }
            sD += (pkS - pkD) / pkS; sH += (s0.pk - o.pk) / s0.pk; ++nD;
            if (o.pk > s0.pk * 1.0001f) ++worseD;
            vD = std::max(vD, o.vmax);
        }
        double cH = 100 * sH / nD, cD = 100 * sD / nD;
        std::printf("D stuck OFF closed loop (%d cases): on-chip models cut %.2f %% | double study cut %.2f %% | worse-than-short %d | Vmax %.1f V\n",
                    nD, cH, cD, worseD, vD);
        if (std::fabs(cH - cD) > 1.0 || vD > 900) ++fails;
        gP.fault = 0;
    }
    // C: replay - random states, raw packets, bit-exact against a direct engine call
    std::mt19937 rng(7); std::uniform_real_distribution<double> U(-1, 1);
    const int NV = 256;
    std::vector<ap_uint<32>> expect(NV);
    gP = makeParams(rpm2w(60000, 4), Ts);
    for (int v = 0; v < NV; ++v) {
        double th = U(rng) * PI, id = -400 + 400 * U(rng), iq = 500 * U(rng);
        double ia[3]; dq_to_abc(id, iq, th, ia);
        st_pkt_t p = pack_state(val_t(ia[0]), val_t(ia[1]), val_t(-ia[0] - ia[1]), coef_t(std::cos(th)), coef_t(std::sin(th)),
                                val_t(800 + 60 * U(rng)), leg_state_t(v % 9));
        for (int k = 0; k < 5; ++k) gmem[5 * v + k] = p.range(32 * k + 31, 32 * k);
        hls::stream<st_pkt_t> s1; hls::stream<dec_pkt_t> d1; s1.write(p); tb_engine_service(s1, d1);
        expect[v] = d1.read();
    }
    runVm(M, 0, State{0, 0, 0, 800}, 2, 0, 0, NV);
    int exact = 0;
    for (int v = 0; v < NV; ++v) exact += (gmem[5 * NV + v] == expect[v]);
    std::printf("C replay: %d/%d decision packets bit-exact\n", exact, NV);
    if (exact != NV) ++fails;
    if (argc > 1) {   // golden replay vectors for the board test
        FILE* f = std::fopen(argv[1], "w");
        if (f) {
            std::fprintf(f, "w0,w1,w2,w3,w4,expected\n");
            for (int v = 0; v < NV; ++v)
                std::fprintf(f, "%u,%u,%u,%u,%u,%u\n", (unsigned)gmem[5 * v], (unsigned)gmem[5 * v + 1], (unsigned)gmem[5 * v + 2],
                             (unsigned)gmem[5 * v + 3], (unsigned)gmem[5 * v + 4], (unsigned)expect[v]);
            std::fclose(f);
        }
    }
    std::printf(fails ? "TB FAIL\n" : "TB PASS\n");
    return fails;
}
