// Published fault reactions as rivals, adapted to the phase-A top switch stuck ON.
//   speed threshold (Politecnico di Torino, 2025): per speed, either short now or open the
//       healthy legs (freewheel) for k x 5 us, then short; k chosen offline per speed.
//   stepwise short (2022): first a two-phase upper short (A+B or A+C, the third leg open) for
//       k x 5 us, chosen by rotor-angle sector, then the full upper short.
// Both are tuned on the training angles (nominal motor) and evaluated on the test angles of
// every condition with the exhaustive option matrices (results/oracle_<cond>_test.bin).
// The VOLTE rows: the plain engine (margin off) and the robust engine (three models, margin J/1024),
// both with the nominal motor values (not told when the true motor changes).
// usage: literature [cond...]
#include "study.hpp"
#include "mpc.hpp"
#include "../hls/src/engine_core.hpp"
using namespace volte;

static const int PW[4] = {729, 81, 9, 1};
static const int OFF = 8;                  // B off, C off
static const int TWO_PHASE[2] = {2, 6};    // B top / C off, B off / C top

static int prefixOption(int state, int k) {   // state for k segments, then the short
    int o = 0;
    for (int j = 0; j < k; ++j) o += state * PW[j];
    return o;
}
static int speedIdx(double rpm) { return rpm < 37500 ? 0 : (rpm < 52500 ? 1 : 2); }
static int sector(double thetaRad) {
    double d = std::fmod(thetaRad * 180 / PI, 360.0); if (d < 0) d += 360;
    return (int)(d / 60.0) % 6;
}

int main(int argc, char** argv) {
    std::vector<std::string> conds;
    for (int i = 1; i < argc; ++i) conds.push_back(argv[i]);
    if (conds.empty()) for (auto& c : allConditions()) conds.push_back(c.name);

    Matrix TR;
    if (!TR.load("../results/oracle_nominal_train.bin")) { std::fprintf(stderr, "no train matrix\n"); return 1; }
    Condition nomc;
    auto tc = makeCases(nomc, 5.0, 1234u);

    // speed threshold: best freewheel length per speed (k = 0 is "short now")
    int kSpeed[3];
    for (int si = 0; si < 3; ++si) {
        double best = INF; kSpeed[si] = 0;
        for (int k = 0; k <= 4; ++k) {
            double sum = 0; int o = prefixOption(OFF, k);
            for (size_t c = 0; c < TR.N; ++c) if (speedIdx(tc[c].rpm) == si) sum += std::min(TR.cost(c, o), 1e6);
            if (sum < best) { best = sum; kSpeed[si] = k; }
        }
    }
    // stepwise short: best (two-phase state, length) per speed and rotor sector
    int optStep[3][6];
    for (int si = 0; si < 3; ++si)
        for (int sec = 0; sec < 6; ++sec) {
            double best = INF; optStep[si][sec] = 0;
            for (int s = 0; s < 2; ++s)
                for (int k = 0; k <= 4; ++k) {
                    int o = prefixOption(TWO_PHASE[s], k);
                    double sum = 0; int n = 0;
                    for (size_t c = 0; c < TR.N; ++c)
                        if (speedIdx(tc[c].rpm) == si && sector(tc[c].meas.theta) == sec) { sum += std::min(TR.cost(c, o), 1e6); ++n; }
                    if (n && sum < best) { best = sum; optStep[si][sec] = o; }
                }
        }
    std::printf("speed threshold: freewheel %d / %d / %d us at 30k / 45k / 60k rpm\n", 5 * kSpeed[0], 5 * kSpeed[1], 5 * kSpeed[2]);

    StoredTable T; T.build();
    std::printf("\n%-18s %-26s %8s %7s %8s %17s\n", "condition", "method", "cut", "worse", "V>900", "engine vs method");
    for (auto& cn : conds) {
        Matrix M;
        if (!M.load("../results/oracle_" + cn + "_test.bin")) { std::printf("%-18s no test matrix\n", cn.c_str()); continue; }
        Condition cond; for (auto& c : allConditions()) if (c.name == cn) cond = c;
        auto cases = makeCases(cond, 0.0, 777u);
        MotorParams Mt = trueMotor(cond), E = engineParams();
        size_t N = cases.size();

        // VOLTE engine (hardware core, double precision, nominal motor values) on the same cases
        std::vector<double> eng(N), rob(N);
        #pragma omp parallel for schedule(dynamic)
        for (long c = 0; c < (long)N; ++c) {
            const Case& k = cases[c];
            double h = 0.5e-6, L = 38e-6, psi = 0.024;
            volte_hw::EngParams<double> P;
            P.kL = h / L; P.kLR = h * E.R / L; P.Ich = psi / L; P.ewl = k.w * psi; P.kC = h / E.C;
            P.cr = std::cos(k.w * h); P.sr = std::sin(k.w * h); P.vlim = 870.0; P.hyst = 1.0; P.eps = 0.5;
            double dth = k.meas.theta - k.x0.theta;
            auto meas = [dth](const State& s) {
                if (dth == 0) return s;
                double ia[3]; dq_to_abc(s.id, s.iq, s.theta, ia);
                State m = s; m.theta = s.theta + dth; abc_to_dq(ia, m.theta, m.id, m.iq); return m;
            };
            auto dec = [&](const State& s, int a) {
                double ia[3]; dq_to_abc(s.id, s.iq, s.theta, ia);
                volte_hw::EngState<double> xs{ia[0], ia[1], ia[2], std::cos(s.theta), std::sin(s.theta), s.vdc};
                return volte_hw::decide<double, 2>(P, xs, a);
            };
            eng[c] = runLoop(Mt, k.w, k.x0, 1e-6, 100e-6, 0.05e-6, autoWindow(k.w, 101e-6), meas, dec).demag;
            // robust engine (hls/src/engine_core.hpp decideRobust): models L x0.8 and psi x0.9, margin J/1024
            volte_hw::EngParams<double> Pr = P; Pr.relShift = 10;
            volte_hw::RobustParams<double> R; R.nmod = 3;
            R.Ich1 = P.Ich / 0.8; R.aL = 1 / 0.8;
            R.Ich2 = P.Ich * 0.9; R.kd2 = P.kL * (0.9 * P.ewl - P.ewl);
            auto decR = [&](const State& s, int a) {
                double ia[3]; dq_to_abc(s.id, s.iq, s.theta, ia);
                volte_hw::EngState<double> xs{ia[0], ia[1], ia[2], std::cos(s.theta), std::sin(s.theta), s.vdc};
                return volte_hw::decideRobust<double, 2>(Pr, R, xs, a);
            };
            rob[c] = runLoop(Mt, k.w, k.x0, 1e-6, 100e-6, 0.05e-6, autoWindow(k.w, 101e-6), meas, decR).demag;
        }
        double sumE = 0; for (double v : eng) sumE += v;

        auto row = [&](const char* name, const std::function<int(size_t)>& pick) {
            double cut = 0, sum = 0; int worse = 0, over = 0;
            for (size_t c = 0; c < N; ++c) {
                size_t i = c * M.O + pick(c), i0 = c * M.O;
                double d = M.demag[i], s = M.demag[i0];
                cut += (s - d) / s; sum += d;
                if (d > s * 1.0001) ++worse;
                if (M.vmax[i] > VLIM) ++over;
            }
            std::printf("%-18s %-26s %7.2f%% %7d %8d %16.2f%%\n", cn.c_str(), name, 100 * cut / N, worse, over, 100 * (sum - sumE) / sum);
        };
        { double cut = 0; int worse = 0;
          for (size_t c = 0; c < N; ++c) { double s = M.demag[c * M.O]; cut += (s - eng[c]) / s; if (eng[c] > s * 1.0001) ++worse; }
          std::printf("%-18s %-26s %7.2f%% %7d %8d %16s\n", cn.c_str(), "VOLTE engine", 100 * cut / N, worse, 0, "-"); }
        { double cut = 0, sum = 0; int worse = 0;
          for (size_t c = 0; c < N; ++c) { double s = M.demag[c * M.O]; cut += (s - rob[c]) / s; sum += rob[c]; if (rob[c] > s * 1.0001) ++worse; }
          std::printf("%-18s %-26s %7.2f%% %7d %8d %16.2f%%\n", cn.c_str(), "VOLTE robust engine", 100 * cut / N, worse, 0, 100 * (sum - sumE) / sum); }
        row("short now", [](size_t) { return 0; });
        row("all off (freewheel 20 us)", [](size_t) { return prefixOption(OFF, 4); });
        row("speed threshold (2025)", [&](size_t c) { return prefixOption(OFF, kSpeed[speedIdx(cases[c].rpm)]); });
        row("stepwise short (2022)", [&](size_t c) { return optStep[speedIdx(cases[c].rpm)][sector(cases[c].meas.theta)]; });
        row("stored table (32 opt.)", [&](size_t c) { return T.lookup(cases[c]); });
        row("best open loop per case", [&](size_t c) {
            int b = 0; for (uint32_t o = 1; o < M.O; ++o) if (M.cost(c, o) < M.cost(c, b)) b = o; return b; });
        std::fflush(stdout);
    }
}
