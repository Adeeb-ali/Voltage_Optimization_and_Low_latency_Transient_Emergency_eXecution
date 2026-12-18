// "Never worse than short now": safety rules for the engine, tested on all conditions.
//   rel r : leave the short only if the predicted gain over shorting is above r x J_short
//   leave : the margin applies only when leaving the short (not while already steering)
//   cap c : reject any state whose predicted peak exceeds (1 - c) x the short-now prediction
//           made at the first decision after the fault (the reference the engine must beat)
// The engine uses the adapted motor values of each condition (as on the board).
// usage: safety [cond...]
#include "study.hpp"
#include "mpc.hpp"
#include "../hls/src/engine_core.hpp"
using namespace volte;
using namespace volte_hw;

struct Rule { double rel, cap; bool leaveOnly = false; };

struct SafeEngine {
    EngParams<double> P; Rule rule; double jstart = -1;
    int decide(EngState<double> x, int applied) {
        double pk0 = 0;
        for (int k = 0; k < 2; ++k) subStep(P, x, applied, pk0);   // compute-delay compensation
        double ib0 = (x.ib - x.ic) * 0.57735026918962576451;
        double start = -(x.ia * x.c + ib0 * x.s);
        double J[NSTATE]; bool bad[NSTATE];
        for (int st = 0; st < NSTATE; ++st) {
            EngState<double> y = x; double pk = start; bad[st] = false;
            for (int k = 0; k < 2; ++k) { subStep(P, y, st, pk); if (y.vdc > P.vlim) bad[st] = true; }
            J[st] = terminalCost(P, y, pk);
        }
        if (jstart < 0) jstart = J[0];
        double limit = (1.0 - rule.cap) * jstart;
        int bst = -1; double best = 0;
        for (int st = 0; st < NSTATE; ++st) {
            if (bad[st]) continue;
            if (st != 0 && rule.cap > 0 && J[st] > limit) continue;
            if (bst < 0 || J[st] < best) { best = J[st]; bst = st; }
        }
        if (bst < 0) return 0;
        double margin = (rule.leaveOnly && applied != 0) ? P.hyst : std::max(P.hyst, rule.rel * J[0]);
        if (bst != 0 && !(best < J[0] - margin)) bst = 0;
        return bst;
    }
};

int main(int argc, char** argv) {
    std::vector<std::string> conds;
    for (int i = 1; i < argc; ++i) conds.push_back(argv[i]);
    if (conds.empty()) for (auto& c : allConditions()) conds.push_back(c.name);
    std::vector<Rule> rules = {{0, 0}, {0.002, 0}, {0.003, 0}, {0.005, 0}, {0.01, 0},
                               {0.01, 0, true}, {0.02, 0, true}, {0.03, 0, true}, {0.05, 0, true}};
    MotorParams E = engineParams();
    std::printf("%-18s %-14s %8s %7s %10s %9s\n", "condition", "rule", "cut", "worse", "max worse", "max Vdc");
    for (auto& cn : conds) {
        Condition cond; for (auto& c : allConditions()) if (c.name == cn) cond = c;
        auto cases = makeCases(cond, 0.0, 777u);
        MotorParams Mt = trueMotor(cond);
        size_t N = cases.size();
        // adapted motor values (ARM estimate with +5 % error on the changed parameters), as exported for the board
        double L = 38e-6 * cond.LScale * (cond.LScale != 1.0 ? 1.05 : 1.0);
        double psi = 0.024 * cond.psiScale * (cond.psiScale != 1.0 ? 1.05 : 1.0);
        std::vector<double> S(N);
        std::vector<std::vector<Result>> R(rules.size(), std::vector<Result>(N));
        #pragma omp parallel for schedule(dynamic)
        for (long c = 0; c < (long)N; ++c) {
            const Case& k = cases[c];
            double twin = autoWindow(k.w, 101e-6);
            SimCfg sc; sc.dt = 0.05e-6; sc.twin = twin;
            S[c] = simulateOption(Mt, k.w, k.x0, 0, sc).demag;
            double dth = k.meas.theta - k.x0.theta;
            auto meas = [dth](const State& s) {
                if (dth == 0) return s;
                double ia[3]; dq_to_abc(s.id, s.iq, s.theta, ia);
                State m = s; m.theta = s.theta + dth; abc_to_dq(ia, m.theta, m.id, m.iq); return m;
            };
            for (size_t ri = 0; ri < rules.size(); ++ri) {
                SafeEngine eng;
                double h = 0.5e-6;
                eng.P.kL = h / L; eng.P.kLR = h * E.R / L; eng.P.Ich = psi / L; eng.P.ewl = k.w * psi; eng.P.kC = h / E.C;
                eng.P.cr = std::cos(k.w * h); eng.P.sr = std::sin(k.w * h); eng.P.vlim = 870.0; eng.P.hyst = 1.0; eng.P.eps = 0.5;
                eng.rule = rules[ri];
                auto dec = [&](const State& s, int a) {
                    double ia[3]; dq_to_abc(s.id, s.iq, s.theta, ia);
                    return eng.decide(EngState<double>{ia[0], ia[1], ia[2], std::cos(s.theta), std::sin(s.theta), s.vdc}, a);
                };
                R[ri][c] = runLoop(Mt, k.w, k.x0, 1e-6, 100e-6, 0.05e-6, twin, meas, dec);
            }
        }
        for (size_t ri = 0; ri < rules.size(); ++ri) {
            double cut = 0, mw = 0, vm = 0; int worse = 0;
            for (size_t c = 0; c < N; ++c) {
                double d = R[ri][c].demag;
                cut += (S[c] - d) / S[c]; vm = std::max(vm, R[ri][c].vmax);
                if (d > S[c] * 1.0001) { ++worse; mw = std::max(mw, (d - S[c]) / S[c]); }
            }
            char nm[40]; std::snprintf(nm, sizeof nm, "%s %.1f%%", rules[ri].leaveOnly ? "leave" : "rel", 100 * rules[ri].rel);
            std::printf("%-18s %-14s %7.2f%% %7d %9.2f%% %8.1f V\n", cn.c_str(), nm, 100 * cut / N, worse, 100 * mw, vm);
        }
        std::fflush(stdout);
    }
}
