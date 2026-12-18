// Three fault types on all 8 conditions:
//   top_on  : phase-A top switch stuck ON  (9 states, short = upper ASC)
//   top_off : phase-A top switch stuck OFF (18 states, short = lower ASC)
//   sensor  : top switch stuck ON and the phase-B current sensor reads wrong
//             (gain +20 %, offset +40 A); with and without reconstruction of i_b from
//             i_a + i_b + i_c = 0 once the sum check flags the sensor
// Rivals: short now, and a 32-option stored table built like the original one (greedy
// selection on the training angles, nominal motor). For top_off the options are 4 x 5 us
// segments of the 18 states (18^4 = 104,976), exhaustively simulated on the training set.
// usage: fault_study oracle_off        (training matrix for top_off, about 2 h on 12 threads)
//        fault_study [cond...]
#include "study.hpp"
#include "../hls/src/engine_core.hpp"
#include <cstring>
#include <chrono>
using namespace volte;

static const int NOPT_OFF = 18 * 18 * 18 * 18;
static const double TS = 1e-6, TMAX = 100e-6, DT = 0.05e-6;

static Gates gatesOf(int fault, int st) {
    int la, lb, lc; volte_hw::legsOf(fault, st, la, lb, lc);
    return Gates{{(uint8_t)la, (uint8_t)lb, (uint8_t)lc}};
}
static int segOf(int fault, int opt, int j) {
    int b = fault == 0 ? 9 : 18, p = 1;
    for (int k = j + 1; k < NSEG; ++k) p *= b;
    return (opt / p) % b;
}

static Result simOption(int fault, const MotorParams& m, double w, const State& x0, int opt, double dt, double twin) {
    auto gf = [&](double t) -> Gates {
        int j = (int)(t / 5e-6);
        return gatesOf(fault, j >= NSEG ? 0 : segOf(fault, opt, j));
    };
    return simulate(m, w, x0, gf, twin, dt);
}

// closed loop with a fault-aware gate map; the decider sees the measured phase currents
using DeciderAbc = std::function<int(const double* iabc, const State& m, int applied)>;
static Result runFault(int fault, const MotorParams& truth, double w, State x, double twin,
                       double dth, bool sensorFault, bool reconstruct, const DeciderAbc& dec) {
    Result r{std::max(0.0, -x.id), 0, x.vdc};
    int applied = 0, next = 0, nper = (int)std::lround(TS / DT), n = (int)std::lround(twin / DT);
    for (int i = 0; i < n; ++i) {
        if (i % nper == 0) {
            applied = next;
            if (i * DT < TMAX) {
                State m = x; m.theta = x.theta + dth;
                double ia[3]; dq_to_abc(x.id, x.iq, x.theta, ia);   // true phase currents
                if (sensorFault) {
                    ia[1] = 1.2 * ia[1] + 40.0;
                    if (reconstruct && std::fabs(ia[0] + ia[1] + ia[2]) > 20.0) ia[1] = -(ia[0] + ia[2]);
                }
                next = dec(ia, m, applied);
            } else next = 0;
        }
        step(truth, w, x, gatesOf(fault, applied), DT);
        r.demag = std::max(r.demag, -x.id);
        r.vmax = std::max(r.vmax, x.vdc);
    }
    return r;
}

static std::vector<int> buildTableOptions(int fault, std::map<int, int>& tab) {
    Matrix TR;
    std::string fn = fault == 0 ? "../results/oracle_nominal_train.bin" : "../results/oracle_off_nominal_train.bin";
    if (!TR.load(fn)) { std::fprintf(stderr, "missing %s\n", fn.c_str()); std::exit(1); }
    std::vector<int> S = selectOptions(TR, 32);
    Condition nomc; auto tc = makeCases(nomc, 5.0, 1234u);
    for (size_t c = 0; c < TR.N; ++c) {
        int b = 0; for (int o : S) if (TR.cost(c, o) < TR.cost(c, b)) b = o;
        tab[StoredTable::keyOf(tc[c].rpm, tc[c].load, tc[c].mode, tc[c].thetaDeg - 5)] = b;
    }
    return S;
}

int main(int argc, char** argv) {
    if (argc > 1 && std::strcmp(argv[1], "oracle_off") == 0) {
        Condition nomc; auto cases = makeCases(nomc, 5.0, 1234u);
        MotorParams m = trueMotor(nomc);
        size_t N = cases.size();
        std::vector<float> demag(N * NOPT_OFF), vmax(N * NOPT_OFF);
        auto t0 = std::chrono::steady_clock::now();
        #pragma omp parallel for schedule(dynamic, 256)
        for (long idx = 0; idx < (long)(N * NOPT_OFF); ++idx) {
            size_t ci = idx / NOPT_OFF; int o = idx % NOPT_OFF;
            Result r = simOption(1, m, cases[ci].w, cases[ci].x0, o, 0.1e-6, autoWindow(cases[ci].w, NSEG * 5e-6));
            demag[idx] = (float)r.demag; vmax[idx] = (float)r.vmax;
        }
        FILE* f = std::fopen("../results/oracle_off_nominal_train.bin", "wb");
        uint32_t n32 = N, o32 = NOPT_OFF;
        std::fwrite(&n32, 4, 1, f); std::fwrite(&o32, 4, 1, f);
        std::fwrite(demag.data(), 4, demag.size(), f); std::fwrite(vmax.data(), 4, vmax.size(), f);
        std::fclose(f);
        std::printf("top_off training matrix: %zu x %d in %.0f s\n", N, NOPT_OFF,
                    std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
        return 0;
    }

    std::vector<std::string> conds;
    for (int i = 1; i < argc; ++i) conds.push_back(argv[i]);
    if (conds.empty()) for (auto& c : allConditions()) conds.push_back(c.name);
    std::map<int, int> tabOn, tabOff;
    buildTableOptions(0, tabOn);
    buildTableOptions(1, tabOff);
    MotorParams E = engineParams();

    std::printf("%-18s %-22s %8s %8s %16s %7s %9s\n", "condition", "fault / method", "cut", "worse", "engine vs table", "", "max Vdc");
    for (auto& cn : conds) {
        Condition cond; for (auto& c : allConditions()) if (c.name == cn) cond = c;
        auto cases = makeCases(cond, 0.0, 777u);
        MotorParams Mt = trueMotor(cond);
        size_t N = cases.size();
        double L = 38e-6 * cond.LScale * (cond.LScale != 1.0 ? 1.05 : 1.0);
        double psi = 0.024 * cond.psiScale * (cond.psiScale != 1.0 ? 1.05 : 1.0);
        // per case: [fault][0 short, 1 table, 2 engine, 3 engine without reconstruction]
        std::vector<std::array<std::array<Result, 4>, 3>> R(N);
        #pragma omp parallel for schedule(dynamic)
        for (long c = 0; c < (long)N; ++c) {
            const Case& k = cases[c];
            double twin = autoWindow(k.w, TMAX + TS), dth = k.meas.theta - k.x0.theta;
            int key = StoredTable::keyOf(k.rpm, k.load, k.mode, k.meas.theta * 180 / PI);
            for (int f = 0; f < 3; ++f) {
                int hw = f == 1 ? 1 : 0;
                volte_hw::EngParams<double> P;
                double h = TS / 2;
                P.kL = h / L; P.kLR = h * E.R / L; P.Ich = psi / L; P.ewl = k.w * psi; P.kC = h / E.C;
                P.cr = std::cos(k.w * h); P.sr = std::sin(k.w * h); P.vlim = 870.0; P.hyst = 1.0; P.eps = 0.5; P.fault = hw;
                auto dec = [&](const double* ia, const State& m, int a) {
                    volte_hw::EngState<double> xs{ia[0], ia[1], ia[2], std::cos(m.theta), std::sin(m.theta), m.vdc};
                    return volte_hw::decide<double, 2>(P, xs, a);
                };
                R[c][f][0] = simOption(hw, Mt, k.w, k.x0, 0, DT, twin);
                R[c][f][1] = simOption(hw, Mt, k.w, k.x0, (hw ? tabOff : tabOn).at(key), DT, twin);
                R[c][f][2] = runFault(hw, Mt, k.w, k.x0, twin, dth, f == 2, true, dec);
                if (f == 2) R[c][f][3] = runFault(hw, Mt, k.w, k.x0, twin, dth, true, false, dec);
            }
        }
        const char* fname[3] = {"top_on", "top_off", "sensor"};
        for (int f = 0; f < 3; ++f) {
            auto row = [&](const char* m, int j) {
                double cut = 0, sum = 0, sumT = 0, vm = 0; int worse = 0;
                for (size_t c = 0; c < N; ++c) {
                    double s = R[c][f][0].demag, d = R[c][f][j].demag;
                    cut += (s - d) / s; sum += d; sumT += R[c][f][1].demag; vm = std::max(vm, R[c][f][j].vmax);
                    if (d > s * 1.0001) ++worse;
                }
                char nm[64]; std::snprintf(nm, sizeof nm, "%s / %s", fname[f], m);
                std::printf("%-18s %-22s %7.2f%% %8d %15.2f%% %7s %8.1f V\n", cn.c_str(), nm, 100 * cut / N, worse,
                            j == 1 ? 0.0 : 100 * (sumT - sum) / sumT, "", vm);
            };
            row("table", 1);
            row(f == 2 ? "engine (reconstr.)" : "engine", 2);
            if (f == 2) row("engine (raw sensor)", 3);
        }
        std::fflush(stdout);
    }
}
