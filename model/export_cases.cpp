// Final consistent evaluation with the hardware engine core + export for the board.
// For every condition: short-now, stored table (32 options), all-off, and the VOLTE
// closed-loop engine (HW core, double precision) on the detailed virtual motor.
// Engine motor values: nominal, or "adapted" (ARM estimate with +5 % error on the
// parameters that changed). Writes ../jupyter/volte/volte_cases.json and ../results/simulation_results.md
#include "study.hpp"
#include "mpc.hpp"
#include "../hls/src/engine_core.hpp"
#include <cstring>
using namespace volte;

struct EngCfg { double L, psi; };

static volte_hw::EngParams<double> hwParams(double w, double Ts, int nsub, const EngCfg& e) {
    MotorParams E = engineParams();
    double h = Ts / nsub;
    volte_hw::EngParams<double> P;
    P.kL = h / e.L; P.kLR = h * E.R / e.L; P.Ich = e.psi / e.L; P.ewl = w * e.psi; P.kC = h / E.C;
    P.cr = std::cos(w * h); P.sr = std::sin(w * h); P.vlim = 870.0; P.hyst = 1.0; P.eps = 0.5;
    return P;
}

int main() {
    StoredTable T; if (!T.build()) { std::fprintf(stderr, "no training matrix\n"); return 1; }
    const double Ts = 1e-6, tmax = 100e-6, dt = 0.05e-6;
    FILE* js = std::fopen("../jupyter/volte/volte_cases.json", "w");
    FILE* md = std::fopen("../results/simulation_results.md", "w");
    std::fprintf(js, "{\n \"Ts\": 1e-6, \"tmax\": 1e-4, \"vlim_engine\": 870.0, \"hyst\": 1.0,\n \"conditions\": [\n");
    std::fprintf(md, "# VOLTE final simulation results (HW engine core, double precision)\n\n"
                     "432 test cases per condition (36 angles x 3 speeds x 2 loads x drive/brake), detailed virtual motor.\n"
                     "Cut = reduction of peak demagnetising current vs. shorting immediately.\n\n"
                     "| condition | engine motor values | all-off: cases > 900 V | table cut | engine cut | engine vs table | engine worse-than-short (max) | engine max Vdc | near-best 5 %% |\n"
                     "|---|---|---|---|---|---|---|---|---|\n");
    auto conds = allConditions();
    for (size_t ci = 0; ci < conds.size(); ++ci) {
        const Condition& cond = conds[ci];
        auto cases = makeCases(cond, 0.0, 777u);
        MotorParams Mt = trueMotor(cond);
        bool changed = cond.psiScale != 1.0 || cond.LScale != 1.0;
        EngCfg nominal{38e-6, 0.024}, adapted{38e-6 * cond.LScale * (cond.LScale != 1.0 ? 1.05 : 1.0),
                                              0.024 * cond.psiScale * (cond.psiScale != 1.0 ? 1.05 : 1.0)};
        for (int variant = 0; variant < (changed ? 2 : 1); ++variant) {
            EngCfg ec = variant == 0 ? nominal : adapted;
            size_t N = cases.size();
            std::vector<Result> rs(N), rt(N), re(N), ro(N);
            #pragma omp parallel for schedule(dynamic)
            for (long c = 0; c < (long)N; ++c) {
                const Case& k = cases[c];
                double twin = autoWindow(k.w, tmax + Ts);
                SimCfg sc; sc.dt = dt; sc.twin = twin;
                rs[c] = simulateOption(Mt, k.w, k.x0, 0, sc);
                rt[c] = simulateOption(Mt, k.w, k.x0, T.lookup(k), sc);
                ro[c] = simulate(Mt, k.w, k.x0, [](double) { return Gates{{0, 2, 2}}; }, twin, dt);
                auto P = hwParams(k.w, Ts, 2, ec);
                double dth = k.meas.theta - k.x0.theta;
                auto meas = [&](const State& s) {
                    if (dth == 0) return s;
                    double ia[3]; dq_to_abc(s.id, s.iq, s.theta, ia);
                    State m = s; m.theta = s.theta + dth; abc_to_dq(ia, m.theta, m.id, m.iq); return m;
                };
                auto dec = [&](const State& m, int app) {
                    double ia[3]; dq_to_abc(m.id, m.iq, m.theta, ia);
                    volte_hw::EngState<double> xs{ia[0], ia[1], ia[2], std::cos(m.theta), std::sin(m.theta), m.vdc};
                    return volte_hw::decide<double, 2>(P, xs, app);
                };
                re[c] = runLoop(Mt, k.w, k.x0, Ts, tmax, dt, twin, meas, dec);
            }
            Stats sT, sE; int offOV = 0; double vmaxE = 0;
            for (size_t c = 0; c < N; ++c) {
                double best = std::min(rt[c].demag, std::min(re[c].demag, rs[c].demag));
                sT.add(rs[c].demag, rt[c].demag, best, rt[c].vmax);
                sE.add(rs[c].demag, re[c].demag, best, re[c].vmax);
                if (ro[c].vmax > VLIM) ++offOV;
                vmaxE = std::max(vmaxE, re[c].vmax);
            }
            double gap = 100 * (sT.sumDemag - sE.sumDemag) / sT.sumDemag;
            std::fprintf(md, "| %s | %s | %d / %zu | %.2f %% | %.2f %% | **%.2f %% lower** | %d (%.2f %%) | %.1f V | %.1f %% |\n",
                         cond.name.c_str(), variant ? "adapted (+5 % error)" : "nominal", offOV, N,
                         100 * sT.sumCut / sT.n, 100 * sE.sumCut / sE.n, gap, sE.worse, 100 * sE.maxWorse, vmaxE,
                         100.0 * sE.near / sE.n);
            std::printf("%-18s %-8s table %.2f%% engine %.2f%% -> %.2f%% lower | worse %d (max %.2f%%) | Vmax %.1f | all-off>900V %d\n",
                        cond.name.c_str(), variant ? "adapted" : "nominal", 100 * sT.sumCut / sT.n, 100 * sE.sumCut / sE.n, gap,
                        sE.worse, 100 * sE.maxWorse, vmaxE, offOV);
            std::fflush(stdout);
            // export the variant the engine would run with (adapted if the condition changed parameters)
            if (variant == (changed ? 1 : 0)) {
                MotorParams& m = Mt;
                std::fprintf(js, "  {\"name\": \"%s\", \"engine_L\": %.6e, \"engine_psi\": %.6e,\n"
                                 "   \"motor\": {\"psi1\": %.6e, \"psi5\": %.6e, \"Ld\": %.6e, \"Lq\": %.6e, \"R\": %.6e, \"satK\": %.6e, \"satI\": %.6e, \"Rimb\": %.6e, \"C\": %.6e, \"vdrop\": %.6e, \"engine_R\": %.6e, \"engine_C\": %.6e},\n"
                                 "   \"cases\": [\n",
                             cond.name.c_str(), ec.L, ec.psi, m.psi1, m.psi5, m.Ld, m.Lq, m.R, m.satK, m.satI, m.Rimb, m.C, m.vdrop,
                             engineParams().R, engineParams().C);
                for (size_t c = 0; c < N; ++c) {
                    const Case& k = cases[c];
                    std::fprintf(js, "    {\"rpm\": %.0f, \"w\": %.6f, \"load\": %.2f, \"mode\": %.0f, \"theta\": %.8f, \"theta_meas\": %.8f, \"id0\": %.6f, \"iq0\": %.6f, \"vdc0\": %.3f, \"table_opt\": %d, \"twin\": %.6e, \"ref_short\": %.3f, \"ref_table\": %.3f, \"ref_engine\": %.3f, \"ref_engine_vmax\": %.3f}%s\n",
                                 k.rpm, k.w, k.load, k.mode, k.x0.theta, k.meas.theta, k.x0.id, k.x0.iq, k.x0.vdc, T.lookup(k),
                                 autoWindow(k.w, tmax + Ts), rs[c].demag, rt[c].demag, re[c].demag, re[c].vmax, c + 1 < N ? "," : "");
                }
                std::fprintf(js, "   ]}%s\n", ci + 1 < conds.size() ? "," : "");
            }
        }
    }
    std::fprintf(js, " ]\n}\n");
    std::fclose(js); std::fclose(md);
}
