// Stage 2: engine vs stored table on every condition.
// usage: study [K=32] [engine_dt_us=0.25] [cond...]
#include "study.hpp"
#include <cstring>
using namespace volte;

int main(int argc, char** argv) {
    int K = argc > 1 ? std::atoi(argv[1]) : 32;
    double edt = (argc > 2 ? std::atof(argv[2]) : 0.25) * 1e-6;
    std::vector<std::string> conds;
    for (int i = 3; i < argc; ++i) conds.push_back(argv[i]);
    if (conds.empty()) for (auto& c : allConditions()) conds.push_back(c.name);

    Matrix TR;
    if (!TR.load("../results/oracle_nominal_train.bin")) { std::fprintf(stderr, "no train matrix\n"); return 1; }
    auto S = selectOptions(TR, K);
    std::printf("option set (%zu):", S.size());
    for (int o : S) std::printf(" %d", o);
    std::printf("\n");
    Condition nomc; auto trainCases = makeCases(nomc, 5.0, 1234u);

    // stored table: key = (speed idx, load idx, mode idx, angle bin) -> best option in S (and in all 6561)
    std::map<int, int> table32, tableAll;
    for (size_t c = 0; c < TR.N; ++c) {
        const Case& k = trainCases[c];
        int si = k.rpm == 30000 ? 0 : (k.rpm == 45000 ? 1 : 2);
        int li = k.load < 0.75 ? 0 : 1, mi = k.mode > 0 ? 0 : 1;
        int bin = (int)std::lround((k.thetaDeg - 5) / 10) % 36;
        int key = ((si * 2 + li) * 2 + mi) * 36 + bin;
        int b = 0; for (int o : S) if (TR.cost(c, o) < TR.cost(c, b)) b = o;
        table32[key] = b;
        int ba = 0; for (int o = 0; o < NOPT; ++o) if (TR.cost(c, o) < TR.cost(c, ba)) ba = o;
        tableAll[key] = ba;
    }
    // training-set fit of the option set
    { double s = 0; for (size_t c = 0; c < TR.N; ++c) { double b = TR.cost(c, 0), m = b; for (int o : S) m = std::min(m, TR.cost(c, o)); s += (b - m) / b; }
      double sa = 0; for (size_t c = 0; c < TR.N; ++c) { double b = TR.cost(c, 0), m = b; for (int o = 0; o < NOPT; ++o) m = std::min(m, TR.cost(c, o)); sa += (b - m) / b; }
      std::printf("train: best-of-set avg cut %.2f %%, best-of-6561 %.2f %%\n", 100 * s / TR.N, 100 * sa / TR.N); }

    MotorParams E = engineParams();
    for (auto& cn : conds) {
        Matrix M;
        if (!M.load("../results/oracle_" + cn + "_test.bin")) { std::printf("[%s] no test matrix yet\n", cn.c_str()); continue; }
        Condition cond; for (auto& c : allConditions()) if (c.name == cn) cond = c;
        auto cases = makeCases(cond, 0.0, 777u);
        MotorParams Mt = trueMotor(cond);
        Stats sOracle, sOracleS, sTab32, sTabAll, sEng, sEngTrue;
        std::vector<int> engChoice(M.N), engTrueChoice(M.N);
        #pragma omp parallel for schedule(dynamic)
        for (long c = 0; c < (long)M.N; ++c) {
            const Case& k = cases[c];
            auto predict = [&](const MotorParams& P, const State& s) {
                int best = 0; double bc = INF;
                for (int o : S) {
                    SimCfg cfg; cfg.dt = edt;
                    Result r = simulateOption(P, k.w, s, o, cfg);
                    double v = r.vmax > VLIM - 20 ? INF : r.demag;   // 20 V safety margin
                    if (v < bc) { bc = v; best = o; }
                }
                return best;
            };
            engChoice[c] = predict(E, k.meas);
            engTrueChoice[c] = predict(Mt, k.x0);   // engine with a perfect model (upper bound)
        }
        for (size_t c = 0; c < M.N; ++c) {
            const Case& k = cases[c];
            double base = M.cost(c, 0);
            double orc = base; for (int o = 0; o < NOPT; ++o) orc = std::min(orc, M.cost(c, o));
            double orS = base; for (int o : S) orS = std::min(orS, M.cost(c, o));
            int si = k.rpm == 30000 ? 0 : (k.rpm == 45000 ? 1 : 2);
            int li = k.load < 0.75 ? 0 : 1, mi = k.mode > 0 ? 0 : 1;
            double mdeg = k.meas.theta * 180 / PI;
            int bin = ((int)std::floor(mdeg / 10.0) % 36 + 36) % 36;
            int key = ((si * 2 + li) * 2 + mi) * 36 + bin;
            auto add = [&](Stats& st, int o) { size_t i = c * M.O + o; st.add(base, M.demag[i], orc, M.vmax[i]); };
            sOracle.add(base, orc, orc, 0);
            sOracleS.add(base, orS, orc, 0);
            add(sTab32, table32[key]);
            add(sTabAll, tableAll[key]);
            add(sEng, engChoice[c]);
            add(sEngTrue, engTrueChoice[c]);
        }
        std::printf("[%s]\n", cn.c_str());
        sOracle.print("oracle (all 6561)");
        sOracleS.print("oracle (32-set)");
        sTab32.print("stored table (32-set)");
        sTabAll.print("stored table (6561)");
        sEng.print("engine (engine model)");
        sEngTrue.print("engine (perfect model)");
        double gap = (sTab32.sumDemag - sEng.sumDemag) / sTab32.sumDemag;
        std::printf("  -> engine harmful current vs table32: %.2f %% lower\n", 100 * gap);
        std::fflush(stdout);
    }
}
