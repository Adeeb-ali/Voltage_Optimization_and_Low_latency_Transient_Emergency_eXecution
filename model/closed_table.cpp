// Closed-loop stored table: the strongest table rival.
// Every decision period the table looks up the next leg state from the measured state
// (speed, rotor angle, id, iq, Vdc) instead of predicting it. It is trained offline to imitate
// the engine (DAgger: the table is run, the states it visits are labelled by the engine,
// repeat), on training angles only, and tested on the test angles.
// Size = dense table, 4 bits per entry (9 states).
// usage: closed_table [cond...]
#include "study.hpp"
#include "mpc.hpp"
#include "../hls/src/engine_core.hpp"
#include <unordered_map>
#include <array>
using namespace volte;

static const double TS = 1e-6, TMAX = 100e-6, DT = 0.05e-6, VLIM_E = 870.0;

struct Grid {
    std::string name;
    int nth, nid, niq, nvd;                 // bins: angle, id, iq, Vdc (speed: 3 trained speeds)
    double id0 = -1800, id1 = 1000, iq0 = -1800, iq1 = 1800, vd0 = 700, vd1 = 880;
    long entries() const { return 3L * nth * nid * niq * nvd; }
    double kb() const { return entries() * 4.0 / 8.0 / 1024.0; }
    static int bin(double v, double a, double b, int n) {
        int i = (int)std::floor((v - a) / (b - a) * n);
        return i < 0 ? 0 : (i >= n ? n - 1 : i);
    }
    long key(int si, const State& m) const {
        double th = std::fmod(m.theta, 2 * PI); if (th < 0) th += 2 * PI;
        int t = (int)(th / (2 * PI) * nth) % nth;
        return (((long)si * nth + t) * nid + bin(m.id, id0, id1, nid)) * niq * nvd
               + (long)bin(m.iq, iq0, iq1, niq) * nvd + bin(m.vdc, vd0, vd1, nvd);
    }
};

static int speedIdx(double rpm) { return rpm < 37500 ? 0 : (rpm < 52500 ? 1 : 2); }

// the engine (teacher): hardware core, double precision, nominal motor values
static volte_hw::EngParams<double> engineParams(double w) {
    MotorParams E = volte::engineParams();
    double h = TS / 2, L = 38e-6, psi = 0.024;
    volte_hw::EngParams<double> P;
    P.kL = h / L; P.kLR = h * E.R / L; P.Ich = psi / L; P.ewl = w * psi; P.kC = h / E.C;
    P.cr = std::cos(w * h); P.sr = std::sin(w * h); P.vlim = VLIM_E; P.hyst = 1.0; P.eps = 0.5;
    return P;
}
static int teacher(const volte_hw::EngParams<double>& P, const State& s, int applied) {
    double ia[3]; dq_to_abc(s.id, s.iq, s.theta, ia);
    volte_hw::EngState<double> xs{ia[0], ia[1], ia[2], std::cos(s.theta), std::sin(s.theta), s.vdc};
    return volte_hw::decide<double, 2>(P, xs, applied);
}

struct Table {
    Grid g;
    std::unordered_map<long, std::array<int, NSTATE>> votes;
    std::unordered_map<long, int> tab;
    void finalize() {
        tab.clear();
        for (auto& kv : votes) {
            int b = 0; for (int s = 1; s < NSTATE; ++s) if (kv.second[s] > kv.second[b]) b = s;
            tab[kv.first] = b;
        }
    }
    double vguard = 1e9;                          // short when the measured DC link exceeds this
    int lookup(int si, const State& m) const {
        if (m.vdc > vguard) return 0;
        auto it = tab.find(g.key(si, m));
        return it == tab.end() ? 0 : it->second;   // unseen cell: short
    }
};

int main(int argc, char** argv) {
    std::vector<std::string> conds;
    for (int i = 1; i < argc; ++i) conds.push_back(argv[i]);
    if (conds.empty()) for (auto& c : allConditions()) conds.push_back(c.name);

    // the 547 KB table fits the 630 KB of PYNQ-Z2 block RAM; the largest is far beyond the chip
    std::vector<Grid> grids = {{"", 36, 12, 12, 4}, {"", 72, 16, 16, 4}, {"", 72, 36, 36, 4}, {"", 144, 48, 48, 8}};
    for (auto& g : grids) {
        char b[64];
        std::snprintf(b, sizeof b, "%.0f KB (%dx%dx%dx%d)", g.kb(), g.nth, g.nid, g.niq, g.nvd);
        g.name = b;
    }

    // training set: nominal motor and unusual currents, training angles (offset 5 deg, never tested)
    Condition nomc, curc; curc.name = "unusual_currents"; curc.curDev = 250;
    std::vector<Case> train = makeCases(nomc, 5.0, 1234u);
    for (auto& k : makeCases(curc, 5.0, 4321u)) train.push_back(k);
    MotorParams Mn = trueMotor(nomc);

    std::vector<Table> tables;
    for (auto& g : grids) tables.push_back(Table{g, {}, {}});

    for (size_t ti = 0; ti < tables.size(); ++ti) {
        Table& T = tables[ti];
        for (int it = 0; it < 4; ++it) {           // iteration 0: engine trajectories; then DAgger
            std::vector<std::vector<std::pair<long, int>>> lab(train.size());
            #pragma omp parallel for schedule(dynamic)
            for (long c = 0; c < (long)train.size(); ++c) {
                const Case& k = train[c];
                auto P = engineParams(k.w);
                int si = speedIdx(k.rpm);
                double twin = autoWindow(k.w, TMAX + TS);
                auto ident = [](const State& s) { return s; };
                Decider dec = [&](const State& m, int applied) {
                    // label with the engine, act with the engine (it 0) or the table (it > 0)
                    int t = teacher(P, m, applied);
                    lab[c].push_back({T.g.key(si, m), t});
                    return it == 0 ? t : T.lookup(si, m);
                };
                runLoop(Mn, k.w, k.x0, TS, TMAX, DT, twin, ident, dec);
            }
            for (auto& v : lab) for (auto& p : v) T.votes[p.first][p.second]++;   // new cells start at zero
            T.finalize();
        }
        std::printf("trained %-28s %8ld cells used of %10ld\n", T.g.name.c_str(), (long)T.tab.size(), T.g.entries());
    }

    if (const char* v = std::getenv("VGUARD")) for (auto& T : tables) T.vguard = std::atof(v);
    StoredTable OT; OT.build();
    std::printf("\n%-20s %-28s %9s %9s %16s %8s\n", "condition", "rival", "cut", "worse", "engine vs rival", "max Vdc");
    for (auto& cn : conds) {
        Condition cond; for (auto& c : allConditions()) if (c.name == cn) cond = c;
        auto cases = makeCases(cond, 0.0, 777u);
        MotorParams Mt = trueMotor(cond);
        size_t N = cases.size();
        std::vector<double> S(N), E(N), O(N);
        std::vector<std::vector<double>> C(tables.size(), std::vector<double>(N));
        std::vector<std::vector<double>> CVc(tables.size(), std::vector<double>(N));
        #pragma omp parallel for schedule(dynamic)
        for (long c = 0; c < (long)N; ++c) {
            const Case& k = cases[c];
            auto P = engineParams(k.w);
            int si = speedIdx(k.rpm);
            double twin = autoWindow(k.w, TMAX + TS);
            SimCfg sc; sc.dt = DT; sc.twin = twin;
            S[c] = simulateOption(Mt, k.w, k.x0, 0, sc).demag;
            O[c] = simulateOption(Mt, k.w, k.x0, OT.lookup(k), sc).demag;
            double dth = k.meas.theta - k.x0.theta;
            auto meas = [dth](const State& s) {
                if (dth == 0) return s;
                double ia[3]; dq_to_abc(s.id, s.iq, s.theta, ia);
                State m = s; m.theta = s.theta + dth; abc_to_dq(ia, m.theta, m.id, m.iq); return m;
            };
            E[c] = runLoop(Mt, k.w, k.x0, TS, TMAX, DT, twin, meas,
                           [&](const State& m, int a) { return teacher(P, m, a); }).demag;
            for (size_t ti = 0; ti < tables.size(); ++ti) {
                Result r = runLoop(Mt, k.w, k.x0, TS, TMAX, DT, twin, meas,
                                   [&](const State& m, int) { return tables[ti].lookup(si, m); });
                C[ti][c] = r.demag; CVc[ti][c] = r.vmax;
            }
        }
        auto line = [&](const char* name, const std::vector<double>& R, double vmax) {
            double cut = 0, sum = 0, sumE = 0; int worse = 0;
            for (size_t c = 0; c < N; ++c) { cut += (S[c] - R[c]) / S[c]; sum += R[c]; sumE += E[c]; if (R[c] > S[c] * 1.0001) ++worse; }
            std::printf("%-20s %-28s %8.2f%% %9d %15.2f%%", cn.c_str(), name, 100 * cut / N, worse, 100 * (sum - sumE) / sum);
            if (vmax > 0) std::printf(" %7.1f V", vmax);
            std::printf("\n");
        };
        line("VOLTE engine", E, 0);
        line("open-loop table (32 opt.)", O, 0);
        for (size_t ti = 0; ti < tables.size(); ++ti) {
            double vm = 0; for (size_t c = 0; c < N; ++c) vm = std::max(vm, CVc[ti][c]);
            line((std::string("closed-loop ") + tables[ti].g.name).c_str(), C[ti], vm);
        }
        std::fflush(stdout);
    }
}
