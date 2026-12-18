// Exhaustive reference ("oracle"): simulate all 6561 options on the detailed
// virtual motor for every case of a condition. Writes demag and vmax matrices.
// usage: oracle <condition-name> <train|test> [dt_us]
#include "cases.hpp"
#include <omp.h>
#include <cstring>
#include <chrono>
using namespace volte;

int main(int argc, char** argv) {
    if (argc < 3) { std::fprintf(stderr, "usage: oracle <cond> <train|test> [dt_us]\n"); return 1; }
    std::string cname = argv[1];
    bool train = std::strcmp(argv[2], "train") == 0;
    double dt = argc > 3 ? std::atof(argv[3]) * 1e-6 : 0.1e-6;
    Condition cond; bool found = false;
    for (auto& c : allConditions()) if (c.name == cname) { cond = c; found = true; }
    if (!found) { std::fprintf(stderr, "unknown condition\n"); return 1; }
    auto cases = makeCases(cond, train ? 5.0 : 0.0, train ? 1234u : 777u);
    MotorParams m = trueMotor(cond);
    size_t N = cases.size();
    std::vector<float> demag(N * NOPT), vmax(N * NOPT);
    auto t0 = std::chrono::steady_clock::now();
    #pragma omp parallel for schedule(dynamic, 64)
    for (long idx = 0; idx < (long)(N * NOPT); ++idx) {
        size_t ci = idx / NOPT; int o = idx % NOPT;
        SimCfg c; c.dt = dt;
        Result r = simulateOption(m, cases[ci].w, cases[ci].x0, o, c);
        demag[idx] = (float)r.demag; vmax[idx] = (float)r.vmax;
    }
    double s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    std::string fn = "../results/oracle_" + cname + "_" + argv[2] + ".bin";
    FILE* f = std::fopen(fn.c_str(), "wb");
    uint32_t n32 = N, o32 = NOPT;
    std::fwrite(&n32, 4, 1, f); std::fwrite(&o32, 4, 1, f);
    std::fwrite(demag.data(), 4, demag.size(), f); std::fwrite(vmax.data(), 4, vmax.size(), f);
    std::fclose(f);
    std::printf("%s %s: %zu cases x %d options in %.1f s -> %s\n", cname.c_str(), argv[2], N, NOPT, s, fn.c_str());
}
