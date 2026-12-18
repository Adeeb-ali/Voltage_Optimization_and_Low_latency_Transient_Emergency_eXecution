// Headroom study: how close is the VOLTE engine to the best achievable shutdown?
// Reference controllers that know the true (detailed) motor exactly and have no time limit:
//   lookN    receding horizon, N-step lookahead (9^N sequences) on the true model, analytic tail cost
//   rollN    receding horizon, N-step lookahead, every sequence followed by the real upper short
//            simulated on the true model until the peak has passed (exact cost; never worse than
//            shorting now, because "short now" is always one of the candidates)
// The best of these is a lower bound on the optimum, i.e. the headroom left for any engine.
// usage: headroom [tmax_us=100] [cond...]
#include "study.hpp"
#include "mpc.hpp"
#include "../hls/src/engine_core.hpp"
#include <chrono>
#include <cstring>
using namespace volte;

static const double DT_TRUE = 0.05e-6;   // true motor step (same as the study)
static const double DT_PRED = 0.10e-6;   // prediction step inside the reference controllers
static const double TS = 1e-6;           // decision period
static const double VLIM_E = 870.0;      // DC-link limit used by every controller

// exact cost of applying the state sequence seq (each for TS) and then the upper short
static double rolloutCost(const MotorParams& M, double w, State x, const int* seq, int n, double tail) {
    double pk = -x.id;
    int per = (int)std::lround(TS / DT_PRED);
    for (int j = 0; j < n; ++j)
        for (int i = 0; i < per; ++i) {
            step(M, w, x, stateGates(seq[j]), DT_PRED);
            pk = std::max(pk, -x.id);
            if (x.vdc > VLIM_E) return INF;
        }
    int nt = (int)std::lround(tail / DT_PRED);
    for (int i = 0; i < nt; ++i) {
        step(M, w, x, ASC, DT_PRED);
        pk = std::max(pk, -x.id);
    }
    return pk;
}

static int rolloutDecide(const MotorParams& M, double w, const State& x, int depth, double tail) {
    int nseq = 1; for (int d = 0; d < depth; ++d) nseq *= NSTATE;
    double best = INF; int bf = 0;
    int seq[4];
    for (int s = 0; s < nseq; ++s) {
        int v = s;
        for (int d = depth - 1; d >= 0; --d) { seq[d] = v % NSTATE; v /= NSTATE; }
        double j = rolloutCost(M, w, x, seq, depth, tail);
        if (j < best - 1e-9) { best = j; bf = seq[0]; }   // ties keep the lower index (short first)
    }
    return bf;
}

struct Method {
    std::string name;
    std::vector<Result> r;
};

int main(int argc, char** argv) {
    double tmax = argc > 1 ? std::atof(argv[1]) * 1e-6 : 100e-6;
    std::vector<std::string> conds;
    for (int i = 2; i < argc; ++i) conds.push_back(argv[i]);
    if (conds.empty()) conds.push_back("nominal");
    const char* only = std::getenv("ONLY");   // optional comma list of method names
    auto want = [&](const char* m) { return !only || std::strstr(only, m); };

    StoredTable T; bool haveTable = T.build();
    std::printf("headroom: tmax %.0f us, Ts 1 us, Vdc limit %.0f V%s\n", tmax * 1e6, VLIM_E,
                haveTable ? "" : " (no stored table: oracle_nominal_train.bin missing)");

    for (auto& cn : conds) {
        Condition cond; for (auto& c : allConditions()) if (c.name == cn) cond = c;
        auto cases = makeCases(cond, 0.0, 777u);
        MotorParams Mt = trueMotor(cond);
        MotorParams E = engineParams();
        size_t N = cases.size();
        Matrix OR; bool haveOracle = OR.load("../results/oracle_" + cn + "_test.bin") && OR.N == N;

        std::vector<Result> rs(N), rt(N);
        std::vector<Method> ms;
        for (const char* m : {"engine", "look1", "look2", "look3", "look4", "roll1", "roll2"})
            if (std::string(m) == "engine" || want(m)) ms.push_back({m, std::vector<Result>(N)});

        auto t0 = std::chrono::steady_clock::now();
        #pragma omp parallel for schedule(dynamic)
        for (long c = 0; c < (long)N; ++c) {
            const Case& k = cases[c];
            double twin = autoWindow(k.w, tmax + TS);
            SimCfg sc; sc.dt = DT_TRUE; sc.twin = twin;
            rs[c] = simulateOption(Mt, k.w, k.x0, 0, sc);
            if (haveTable) rt[c] = simulateOption(Mt, k.w, k.x0, T.lookup(k), sc);
            auto ident = [](const State& s) { return s; };
            double tail = 1.1 * 2 * PI / k.w;
            for (auto& m : ms) {
                Decider dec;
                if (m.name == "engine") {
                    // the hardware engine core (double precision), nominal motor values, as in export_cases
                    double h = TS / 2, L = 38e-6, psi = 0.024;
                    volte_hw::EngParams<double> P;
                    P.kL = h / L; P.kLR = h * E.R / L; P.Ich = psi / L; P.ewl = k.w * psi; P.kC = h / E.C;
                    P.cr = std::cos(k.w * h); P.sr = std::sin(k.w * h); P.vlim = VLIM_E; P.hyst = 1.0; P.eps = 0.5;
                    dec = [P](const State& s, int applied) {
                        double ia[3]; dq_to_abc(s.id, s.iq, s.theta, ia);
                        volte_hw::EngState<double> xs{ia[0], ia[1], ia[2], std::cos(s.theta), std::sin(s.theta), s.vdc};
                        return volte_hw::decide<double, 2>(P, xs, applied);
                    };
                } else if (m.name.rfind("look", 0) == 0) {
                    MpcCfg mc; mc.Ts = TS; mc.depth = m.name[4] - '0'; mc.sub = 10; mc.tmax = tmax;
                    mc.vmargin = 900.0 - VLIM_E; mc.hyst = 0.0;
                    MpcEngine eng{Mt, mc, k.w};
                    dec = [eng, Mt, k, mc](const State& s, int applied) {
                        State p = s;   // compensate the one-period compute delay with the true model
                        for (int i = 0; i < mc.sub; ++i) step(Mt, k.w, p, stateGates(applied), TS / mc.sub);
                        return eng.decide(p);
                    };
                } else {
                    int depth = m.name[4] - '0';
                    dec = [Mt, k, depth, tail](const State& s, int applied) {
                        State p = s;
                        int per = (int)std::lround(TS / DT_PRED);
                        for (int i = 0; i < per; ++i) step(Mt, k.w, p, stateGates(applied), DT_PRED);
                        return rolloutDecide(Mt, k.w, p, depth, tail);
                    };
                }
                m.r[c] = runLoop(Mt, k.w, k.x0, TS, tmax, DT_TRUE, twin, ident, dec);
            }
        }
        double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();

        std::printf("[%s] %zu cases, %.0f s\n", cn.c_str(), N, secs);
        auto report = [&](const char* name, const std::vector<Result>& r) {
            Stats s; double vmax = 0;
            for (size_t c = 0; c < N; ++c) { s.add(rs[c].demag, r[c].demag, r[c].demag, r[c].vmax); vmax = std::max(vmax, r[c].vmax); }
            double sumT = 0; for (size_t c = 0; c < N; ++c) sumT += rt[c].demag;
            std::printf("  %-26s cut %6.2f %% | worse %3d (max %.2f %%) | max Vdc %6.1f V", name,
                        100 * s.sumCut / N, s.worse, 100 * s.maxWorse, vmax);
            if (haveTable) std::printf(" | vs table %6.2f %% lower", 100 * (sumT - s.sumDemag) / sumT);
            std::printf("\n");
        };
        if (haveTable) report("stored table (32 opt.)", rt);
        if (haveOracle) {
            std::vector<Result> ro(N);
            for (size_t c = 0; c < N; ++c) {
                double b = INF; for (uint32_t o = 0; o < OR.O; ++o) b = std::min(b, OR.cost(c, o));
                ro[c] = Result{b, 0, 0};
            }
            report("best open loop (6561, per case)", ro);
        }
        for (auto& m : ms) report(m.name.c_str(), m.r);
        std::fflush(stdout);
    }
}
