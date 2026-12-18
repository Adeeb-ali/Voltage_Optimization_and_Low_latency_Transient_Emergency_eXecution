// Probe the single worst fault of a condition: is it physically uncuttable, or just hard to find?
// 1. the fault's starting state and when the short-circuit peak happens
// 2. best of all 6,561 open-loop 4 x 5 us patterns
// 3. long sequences: NSEGL segments of TSEGL each (any of the 9 states), found by coordinate descent
//    with random restarts on the true motor, followed by the upper short
// usage: probe_worst [cond] [rank=0]
#include "study.hpp"
#include <algorithm>
#include <random>
using namespace volte;

static const double DT = 0.05e-6, VLIM_P = 870.0;

static double runSeq(const MotorParams& M, double w, State x, const std::vector<int>& seq, double tseg, double twin, double* tpk = nullptr) {
    double pk = std::max(0.0, -x.id), tp = 0; int per = (int)std::lround(tseg / DT), n = (int)std::lround(twin / DT);
    for (int i = 0; i < n; ++i) {
        int j = i / per; Gates g = j < (int)seq.size() ? stateGates(seq[j]) : ASC;
        step(M, w, x, g, DT);
        if (x.vdc > VLIM_P) return INF;
        if (-x.id > pk) { pk = -x.id; tp = (i + 1) * DT; }
    }
    if (tpk) *tpk = tp;
    return pk;
}

int main(int argc, char** argv) {
    std::string cn = argc > 1 ? argv[1] : "nominal"; int rank = argc > 2 ? std::atoi(argv[2]) : 0;
    Condition cond; for (auto& c : allConditions()) if (c.name == cn) cond = c;
    auto cases = makeCases(cond, 0.0, 777u);
    MotorParams Mt = trueMotor(cond);
    SimCfg sc; sc.dt = DT;
    std::vector<std::pair<double, size_t>> S;
    for (size_t c = 0; c < cases.size(); ++c) { const Case& k = cases[c]; sc.twin = autoWindow(k.w, 101e-6); S.push_back({simulateOption(Mt, k.w, k.x0, 0, sc).demag, c}); }
    std::sort(S.rbegin(), S.rend());
    const Case& k = std::getenv("CASE") ? cases[std::atoi(std::getenv("CASE"))] : cases[S[rank].second];
    double twin = autoWindow(k.w, 400e-6), Te = 2 * PI / k.w;
    double tpk; double s0 = runSeq(Mt, k.w, k.x0, {}, 5e-6, twin, &tpk);
    std::printf("[%s] fault rank %d: %.0f rpm, load %.1f, mode %+.0f, angle %.0f deg\n", cn.c_str(), rank, k.rpm, k.load, k.mode, k.thetaDeg);
    std::printf("  start: id %.0f A, iq %.0f A, Vdc %.0f V | electrical period %.0f us\n", k.x0.id, k.x0.iq, k.x0.vdc, Te * 1e6);
    std::printf("  short now: peak %.1f A at t = %.0f us\n", s0, tpk * 1e6);

    // 2. 6,561 open-loop 4 x 5 us patterns
    double best4 = INF; int bo = 0;
    #pragma omp parallel for
    for (int o = 0; o < 6561; ++o) {
        std::vector<int> seq(4); int v = o; for (int j = 3; j >= 0; --j) { seq[j] = v % 9; v /= 9; }
        double c = runSeq(Mt, k.w, k.x0, seq, 5e-6, twin);
        #pragma omp critical
        if (c < best4) { best4 = c; bo = o; }
    }
    std::printf("  best 4 x 5 us pattern: %.1f A (cut %.2f %%)\n", best4, 100 * (s0 - best4) / s0);

    // 3. long sequences by coordinate descent with restarts
    for (auto cfg : std::vector<std::pair<int, double>>{{20, 5e-6}, {40, 2e-6}, {60, 5e-6}}) {
        int NS = cfg.first; double ts = cfg.second;
        double gbest = INF; std::vector<int> gseq;
        #pragma omp parallel for schedule(dynamic)
        for (int r = 0; r < 32; ++r) {
            std::mt19937 rng(1000 + r);
            std::vector<int> seq(NS, 0);
            if (r > 0) for (auto& s : seq) s = (rng() % 3 == 0) ? (int)(rng() % 9) : 0;
            double c = runSeq(Mt, k.w, k.x0, seq, ts, twin);
            for (int pass = 0; pass < 6; ++pass) {
                bool imp = false;
                for (int j = 0; j < NS; ++j) {
                    int keep = seq[j];
                    for (int s = 0; s < 9; ++s) { if (s == keep) continue; seq[j] = s; double cc = runSeq(Mt, k.w, k.x0, seq, ts, twin); if (cc < c - 1e-6) { c = cc; keep = s; imp = true; } }
                    seq[j] = keep;
                }
                if (!imp) break;
            }
            #pragma omp critical
            if (c < gbest) { gbest = c; gseq = seq; }
        }
        std::printf("  best %3d x %2.0f us sequence (search): %.1f A (cut %.2f %%)  first states:", NS, ts * 1e6, gbest, 100 * (s0 - gbest) / s0);
        for (int j = 0; j < std::min(NS, 24); ++j) std::printf(" %d", gseq[j]);
        std::printf("\n"); std::fflush(stdout);
    }
}
