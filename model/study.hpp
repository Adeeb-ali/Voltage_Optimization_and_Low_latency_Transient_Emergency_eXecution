// Shared analysis helpers: matrices, option-set selection, stored table, engine.
#pragma once
#include "cases.hpp"
#include <omp.h>
#include <limits>
#include <map>
#include <set>

namespace volte {

constexpr double VLIM = 900.0;
constexpr double INF = 1e30;

struct Matrix {
    uint32_t N = 0, O = 0;
    std::vector<float> demag, vmax;
    bool load(const std::string& fn) {
        FILE* f = std::fopen(fn.c_str(), "rb");
        if (!f) return false;
        if (std::fread(&N, 4, 1, f) != 1 || std::fread(&O, 4, 1, f) != 1) { std::fclose(f); return false; }
        demag.resize((size_t)N * O); vmax.resize((size_t)N * O);
        size_t a = std::fread(demag.data(), 4, demag.size(), f);
        size_t b = std::fread(vmax.data(), 4, vmax.size(), f);
        std::fclose(f);
        return a == demag.size() && b == vmax.size();
    }
    double cost(size_t c, int o) const {
        size_t i = c * O + o;
        return vmax[i] > VLIM ? INF : demag[i];
    }
};

// Greedy option-set selection maximizing average cut on the training matrix.
inline std::vector<int> selectOptions(const Matrix& M, int K) {
    std::vector<int> S = {0};
    std::vector<double> best(M.N);
    for (size_t c = 0; c < M.N; ++c) best[c] = M.cost(c, 0);
    while ((int)S.size() < K) {
        int bo = -1; double bgain = -1;
        #pragma omp parallel
        {
            int lo = -1; double lg = -1;
            #pragma omp for nowait
            for (int o = 0; o < (int)M.O; ++o) {
                double g = 0;
                for (size_t c = 0; c < M.N; ++c) {
                    double v = M.cost(c, o);
                    if (v < best[c]) g += (best[c] - v) / M.cost(c, 0);
                }
                if (g > lg) { lg = g; lo = o; }
            }
            #pragma omp critical
            if (lg > bgain || (lg == bgain && lo < bo)) { bgain = lg; bo = lo; }
        }
        if (bo < 0 || bgain <= 0) break;
        S.push_back(bo);
        for (size_t c = 0; c < M.N; ++c) best[c] = std::min(best[c], M.cost(c, bo));
    }
    return S;
}

struct Stats {
    double sumCut = 0, worstCut = 1e9; int n = 0, near = 0, worse = 0, viol = 0;
    double sumDemag = 0, maxWorse = 0;
    void add(double base, double chosen, double oracle, double vmax) {
        double cut = (base - chosen) / base;
        sumCut += cut; worstCut = std::min(worstCut, cut); ++n;
        sumDemag += chosen;
        if (chosen <= oracle * 1.05) ++near;
        if (chosen > base * 1.0001) { ++worse; maxWorse = std::max(maxWorse, (chosen - base) / base); }
        if (vmax > VLIM) ++viol;
    }
    void print(const char* name) const {
        std::printf("  %-28s avg cut %6.2f %% | near-best(5%%) %5.1f %% | worse-than-short %3d (max %.1f%%) | V>900 %3d | mean demag %7.1f A\n",
                    name, 100 * sumCut / n, 100.0 * near / n, worse, 100 * maxWorse, viol, sumDemag / n);
    }
};

} // namespace volte

namespace volte {
// Stored-table rival: built offline from the nominal training matrix with the 32-option set.
struct StoredTable {
    std::vector<int> S;
    std::map<int, int> tab;
    static int keyOf(double rpm, double load, double mode, double thetaDeg) {
        int si = rpm < 37500 ? 0 : (rpm < 52500 ? 1 : 2);
        int li = load < 0.75 ? 0 : 1, mi = mode > 0 ? 0 : 1;
        int bin = ((int)std::floor(thetaDeg / 10.0) % 36 + 36) % 36;
        return ((si * 2 + li) * 2 + mi) * 36 + bin;
    }
    bool build(int K = 32) {
        Matrix TR;
        if (!TR.load("../results/oracle_nominal_train.bin")) return false;
        S = selectOptions(TR, K);
        Condition nomc; auto tc = makeCases(nomc, 5.0, 1234u);
        for (size_t c = 0; c < TR.N; ++c) {
            int b = 0; for (int o : S) if (TR.cost(c, o) < TR.cost(c, b)) b = o;
            // training angle 10k+5 covers measured angles [10k, 10k+10)
            tab[keyOf(tc[c].rpm, tc[c].load, tc[c].mode, tc[c].thetaDeg - 5)] = b;
        }
        return true;
    }
    int lookup(const Case& k) const {
        return tab.at(keyOf(k.rpm, k.load, k.mode, k.meas.theta * 180 / PI));
    }
};
}
