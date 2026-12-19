// Worst-case study: how do the controllers do on the hardest faults?
// For each condition, the "worst set" is the 10 % of faults with the highest short-circuit peak.
// Methods: short now, the hardware engine core with several steering windows (tmax), and the
// roll2 reference controller (true motor, exact cost) on the worst set only.
// usage: worstcase [cond...]
//   env TMAX="100,200,300" steering windows; ROLL=1 also runs roll2 on the worst set; LIST=1 lists faults cut < 5 %
//   RELSH=n margin J/2^n; ENGL/ENGPSI engine L/psi scale; LSCALE/PSCALE true-motor override
//   ADAPT=1 online L/psi least-squares estimator (tried, rejected: per-fault spread too large on a salient motor)
//   ROBUST=3 HYB=1 DELAYNOM=2 CANDAPPROX=1 CLAMPONLY=1: robust 3-model engine (nominal, L x RL, psi x RP)
#include "study.hpp"
#include "mpc.hpp"
#include "../hls/src/engine_core.hpp"
#include <algorithm>
#include <cstring>
#include <sstream>
#include <memory>
using namespace volte;

static const double DT_TRUE = 0.05e-6, DT_PRED = 0.10e-6, TS = 1e-6, VLIM_E = 870.0;

static double rolloutCost(const MotorParams& M, double w, State x, const int* seq, int n, double tail) {
    double pk = -x.id; int per = (int)std::lround(TS / DT_PRED);
    for (int j = 0; j < n; ++j)
        for (int i = 0; i < per; ++i) { step(M, w, x, stateGates(seq[j]), DT_PRED); pk = std::max(pk, -x.id); if (x.vdc > VLIM_E) return INF; }
    int nt = (int)std::lround(tail / DT_PRED);
    for (int i = 0; i < nt; ++i) { step(M, w, x, ASC, DT_PRED); pk = std::max(pk, -x.id); }
    return pk;
}
static int roll2(const MotorParams& M, double w, const State& x, double tail) {
    double best = INF; int bf = 0; int seq[2];
    for (int s = 0; s < NSTATE * NSTATE; ++s) {
        seq[0] = s / NSTATE; seq[1] = s % NSTATE;
        double j = rolloutCost(M, w, x, seq, 2, tail);
        if (j < best - 1e-9) { best = j; bf = seq[0]; }
    }
    return bf;
}

// Online L / psi estimator: least squares on the measured one-period current steps.
//   di_k = Ts*g*[(v_k - vn) - R*i_k] + Ts*w*Ich*s_k      g = 1/L, Ich = psi/L, s_k = sin(theta - k*120deg)
// Used only after periods whose legs were all clamped (no OFF leg), so v is known.
// Prior: the nominal values with weight W0 (in periods). The engine then uses
//   L = L_nom * (g_ref / g_est), Ich = Ich_est * (Ich_ref_scale) via ratios to a reference fit.
struct Estimator {
    double S11, S12, S22, B1, B2; int n = 0;
    void init(double g0, double I0, double wg, double wI) { // prior as pseudo-observations
        S11 = wg; S12 = 0; S22 = wI; B1 = wg * g0; B2 = wI * I0; n = 0;
    }
    void add(double u1, double u2, double y) { S11 += u1 * u1; S12 += u1 * u2; S22 += u2 * u2; B1 += u1 * y; B2 += u2 * y; }
    bool solve(double& g, double& I) const {
        double det = S11 * S22 - S12 * S12; if (det <= 0) return false;
        g = (S22 * B1 - S12 * B2) / det; I = (S11 * B2 - S12 * B1) / det; return true;
    }
};

static double envd(const char* n, double d) { const char* v = std::getenv(n); return v ? std::atof(v) : d; }
static std::vector<std::pair<double,double>> g_cal;
static volte_hw::EngParams<double> makeP(double w, double R, double C, double L, double psi) {
    double h = TS / 2; volte_hw::EngParams<double> P;
    P.kL = h / L; P.kLR = h * R / L; P.Ich = psi / L; P.ewl = w * psi; P.kC = h / C;
    P.cr = std::cos(w * h); P.sr = std::sin(w * h); P.vlim = VLIM_E; P.hyst = 1.0; P.eps = 0.5; P.relShift = (int)envd("RELSH", 0);
    return P;
}
Decider engineDecider(const Case& k, const MotorParams& E) {
    double L0 = 38e-6 * envd("ENGL", 1.0), psi0 = 0.024 * envd("ENGPSI", 1.0);
    auto P = makeP(k.w, E.R, E.C, L0, psi0);
    if (std::getenv("HWROBUST")) {   // the shared reference volte_hw::decideRobust (what the IP implements)
        volte_hw::RobustParams<double> R; R.nmod = (int)envd("HWROBUST", 3);
        auto P1 = makeP(k.w, E.R, E.C, L0 * envd("RL", 0.8), psi0);
        auto P2 = makeP(k.w, E.R, E.C, L0, psi0 * envd("RP", 0.9));
        R.Ich1 = P1.Ich; R.aL = P1.kL / P.kL;
        R.Ich2 = P2.Ich; R.kd2 = P.kL * (P2.ewl - P.ewl);
        return [P, R](const State& s, int applied) {
            double ia[3]; dq_to_abc(s.id, s.iq, s.theta, ia);
            volte_hw::EngState<double> xs{ia[0], ia[1], ia[2], std::cos(s.theta), std::sin(s.theta), s.vdc};
            return volte_hw::decideRobust<double, 2>(P, R, xs, applied);
        };
    }
    if (std::getenv("ROBUST")) {
        // robust: each candidate scored under M models; regret_m = J_m(st) - J_m(short);
        // pick the state with the smallest worst-case regret (must be < -margin under every model)
        std::vector<volte_hw::EngParams<double>> Ps;
        std::vector<double> Ls = {1.0, envd("RL", 0.8)}, Ps_ = {1.0, envd("RP", 0.9)};
        int mode = (int)envd("ROBUST", 1);
        for (double a : Ls) for (double b : Ps_) Ps.push_back(makeP(k.w, E.R, E.C, L0 * a, psi0 * b));
        if (mode == 2) { Ps.clear(); for (double a : Ls) Ps.push_back(makeP(k.w, E.R, E.C, L0 * a, psi0)); }
        if (mode == 4) { Ps.clear(); Ps.push_back(makeP(k.w, E.R, E.C, L0, psi0)); Ps.push_back(makeP(k.w, E.R, E.C, L0 * Ls[1], psi0 * Ps_[1])); }
        if (mode == 3) { Ps.clear(); Ps.push_back(makeP(k.w, E.R, E.C, L0, psi0)); Ps.push_back(makeP(k.w, E.R, E.C, L0 * Ls[1], psi0)); Ps.push_back(makeP(k.w, E.R, E.C, L0, psi0 * Ps_[1])); }
        bool hybrid = envd("HYB", 0) > 0; int delayNom = (int)envd("DELAYNOM", 0); bool candApprox = envd("CANDAPPROX", 0) > 0; int candApproxOnly = (int)envd("CAONLY", 0); bool clampOnly = envd("CLAMPONLY", 0) > 0; bool clampSet = envd("CLAMPSET", 0) > 0;
        return [Ps, hybrid, delayNom, candApprox, candApproxOnly, clampOnly, clampSet](const State& s, int applied) {
            double J0n[9];
            double ia[3]; dq_to_abc(s.id, s.iq, s.theta, ia);
            double worst[9]; bool bad[9];
            for (int q = 0; q < 9; ++q) { worst[q] = -1e30; bad[q] = false; }
            double margin = 0;
            volte_hw::EngState<double> xn{ia[0], ia[1], ia[2], std::cos(s.theta), std::sin(s.theta), s.vdc};
            { double pk0 = 0; for (int j = 0; j < 2; ++j) volte_hw::subStep(Ps[0], xn, applied, pk0); }
            volte_hw::EngState<double> Yn[9]; double Ec[3] = {0, 0, 0};
            { double c = xn.c, sn = xn.s; for (int j = 0; j < 2; ++j) { auto A = volte_hw::angleStep(Ps[0], c, sn); for (int q = 0; q < 3; ++q) Ec[q] += A.e[q]; c = A.c; sn = A.s; } }
            for (auto& P : Ps) {
                volte_hw::EngState<double> x{ia[0], ia[1], ia[2], std::cos(s.theta), std::sin(s.theta), s.vdc};
                double pk0 = 0;
                if (delayNom == 1) x = xn;
                else if (delayNom == 2) {
                    // approximate per-model delay step from the nominal one:
                    //   current increment scaled by kL_m / kL_0 (L model);
                    //   back-emf part rescaled by ewl_m / ewl_0 (psi model): di_e = -kL * e per sub-step
                    double a = P.kL / Ps[0].kL, r = P.ewl / Ps[0].ewl;
                    double i0[3] = {x.ia, x.ib, x.ic}, in[3] = {xn.ia, xn.ib, xn.ic}, esum[3] = {0, 0, 0};
                    double c = x.c, sn = x.s;
                    for (int j = 0; j < 2; ++j) { auto A = volte_hw::angleStep(Ps[0], c, sn); for (int q = 0; q < 3; ++q) esum[q] += A.e[q]; c = A.c; sn = A.s; }
                    double o[3];
                    for (int q = 0; q < 3; ++q) o[q] = i0[q] + a * (in[q] - i0[q]) - (r - 1) * P.kL * esum[q];
                    x.ia = o[0]; x.ib = o[1]; x.ic = o[2]; x.c = xn.c; x.s = xn.s; x.vdc = x.vdc + a * (xn.vdc - x.vdc);
                }
                else for (int j = 0; j < 2; ++j) volte_hw::subStep(P, x, applied, pk0);
                double ib0 = (x.ib - x.ic) * 0.57735026918962576451, start = -(x.ia * x.c + ib0 * x.s);
                double J[9];
                for (int q = 0; q < 9; ++q) {
                    auto y = x; double pk = start;
                    if (candApprox && &P != &Ps[0] && (candApproxOnly == 0 || (int)(&P - &Ps[0]) == candApproxOnly) && (!clampOnly || (volte_hw::legB(q) != 2 && volte_hw::legC(q) != 2))) {
                        // end state from the nominal candidate: increments scaled by kL_m/kL_0, back-emf part by ewl_m/ewl_0
                        double a = P.kL / Ps[0].kL, r = P.ewl / Ps[0].ewl;
                        const auto& yn = Yn[q];
                        y.ia = x.ia + a * (yn.ia - xn.ia) - (r - 1) * P.kL * Ec[0];
                        y.ib = x.ib + a * (yn.ib - xn.ib) - (r - 1) * P.kL * Ec[1];
                        y.ic = x.ic + a * (yn.ic - xn.ic) - (r - 1) * P.kL * Ec[2];
                        y.vdc = x.vdc + a * (yn.vdc - xn.vdc); y.c = yn.c; y.s = yn.s;
                        if (y.vdc > P.vlim) bad[q] = true;
                        double ib = (y.ib - y.ic) * 0.57735026918962576451;
                        pk = std::max(pk, -(y.ia * y.c + ib * y.s));
                    } else
                    for (int j = 0; j < 2; ++j) { volte_hw::subStep(P, y, q, pk); if (y.vdc > P.vlim) bad[q] = true; }
                    if (&P == &Ps[0]) Yn[q] = y;
                    J[q] = volte_hw::terminalCost(P, y, pk);
                }
                if (&P == &Ps[0]) for (int q = 0; q < 9; ++q) J0n[q] = J[q] - J[0];
                margin = std::max(margin, volte_hw::shortMargin(P, J[0]));
                for (int q = 1; q < 9; ++q) worst[q] = std::max(worst[q], J[q] - J[0]);
            }
            if (clampSet) for (int q = 0; q < 9; ++q) if (volte_hw::legB(q) == 2 || volte_hw::legC(q) == 2) bad[q] = true;
            int b = 0; double bv = -margin;
            if (hybrid) {   // best by the first (nominal) model among those every model accepts
                double bj = 1e30;
                for (int q = 1; q < 9; ++q) if (!bad[q] && worst[q] < -margin && J0n[q] < bj) { bj = J0n[q]; b = q; }
                return b;
            }
            for (int q = 1; q < 9; ++q) if (!bad[q] && worst[q] < bv) { bv = worst[q]; b = q; }
            return b;
        };
    }
    if (!std::getenv("ADAPT")) return [P](const State& s, int applied) {
        double ia[3]; dq_to_abc(s.id, s.iq, s.theta, ia);
        volte_hw::EngState<double> xs{ia[0], ia[1], ia[2], std::cos(s.theta), std::sin(s.theta), s.vdc};
        return volte_hw::decide<double, 2>(P, xs, applied);
    };
    // adaptive: the regression's own reference values (fit on the nominal motor) map the
    // isotropic fit onto the engine's d-axis L and psi
    double gref = envd("GREF", 1.0 / L0), Iref = envd("IREF", psi0 / L0);
    // prior weight in equivalent periods: typical |u1| ~ Ts*400 V, |u2| ~ Ts*w
    double np = envd("W0", 20.0), wg = np * 3 * std::pow(TS * 400, 2), wI = np * 1.5 * std::pow(TS * k.w, 2);
    struct St { Estimator est; bool have = false; State prev; int prevApplied = 0; volte_hw::EngParams<double> P; double g = 0, I = 0; int nup = 0; };
    auto st = std::make_shared<St>(); st->est.init(gref, Iref, wg, wI); st->P = P;
    double w = k.w, R = E.R, C = E.C;
    return [st, w, R, C, L0, psi0, gref, Iref](const State& s, int applied) {
        double ia[3]; dq_to_abc(s.id, s.iq, s.theta, ia);
        if (st->have) {
            int la, lb, lc; volte_hw::legsOf(0, st->prevApplied, la, lb, lc);
            if (la != 2 && lb != 2 && lc != 2) {
                double ip[3]; dq_to_abc(st->prev.id, st->prev.iq, st->prev.theta, ip);
                double v[3] = {la == 0 ? st->prev.vdc : 0, lb == 0 ? st->prev.vdc : 0, lc == 0 ? st->prev.vdc : 0};
                double vn = (v[0] + v[1] + v[2]) / 3, thm = st->prev.theta + w * TS / 2;
                for (int q = 0; q < 3; ++q) {
                    double im = 0.5 * (ip[q] + ia[q]);
                    double u1 = TS * ((v[q] - vn) - R * im), u2 = TS * w * std::sin(thm - q * 2 * PI / 3);
                    st->est.add(u1, u2, ia[q] - ip[q]);
                }
                double g, I;
                if (st->est.solve(g, I) && g > 0 && I > 0) {
                    st->g = g; st->I = I; ++st->nup;
                    if (std::getenv("CAL") && st->nup == (int)envd("CALN", 20)) { _Pragma("omp critical") { g_cal.push_back({g, I}); } }
                    int am = (int)envd("AMODE", 0);
                    double r = I / Iref;
                    double Ls = am == 1 ? L0 : (am == 2 ? L0 / r : (am == 3 ? L0 / std::sqrt(r) : L0 * gref / g));
                    double ps = psi0 * r * (Ls / L0);            // psi = Ich * L
                    st->P = makeP(w, R, C, Ls, ps);
                }
            }
        }
        st->prev = s; st->prevApplied = applied; st->have = true;
        volte_hw::EngState<double> xs{ia[0], ia[1], ia[2], std::cos(s.theta), std::sin(s.theta), s.vdc};
        return volte_hw::decide<double, 2>(st->P, xs, applied);
    };
}

int main(int argc, char** argv) {
    std::vector<std::string> conds;
    for (int i = 1; i < argc; ++i) conds.push_back(argv[i]);
    if (conds.empty()) for (auto& c : allConditions()) conds.push_back(c.name);
    std::vector<double> tmaxs;
    { std::stringstream ss(std::getenv("TMAX") ? std::getenv("TMAX") : "100,200,300,500"); std::string t;
      while (std::getline(ss, t, ',')) tmaxs.push_back(std::atof(t.c_str()) * 1e-6); }
    bool doRoll = std::getenv("ROLL") != nullptr;
    auto ident = [](const State& s) { return s; };

    for (auto& cn : conds) {
        Condition cond; for (auto& c : allConditions()) if (c.name == cn) cond = c;
        if (std::getenv("LSCALE")) cond.LScale = envd("LSCALE", 1.0);
        if (std::getenv("PSCALE")) cond.psiScale = envd("PSCALE", 1.0);
        auto cases = makeCases(cond, 0.0, 777u);
        MotorParams Mt = trueMotor(cond), E = engineParams();
        size_t N = cases.size();
        double tlong = *std::max_element(tmaxs.begin(), tmaxs.end());
        std::vector<double> S(N);
        std::vector<std::vector<double>> R(tmaxs.size(), std::vector<double>(N));
        #pragma omp parallel for schedule(dynamic)
        for (long c = 0; c < (long)N; ++c) {
            const Case& k = cases[c];
            double twin = autoWindow(k.w, tlong + TS);
            SimCfg sc; sc.dt = DT_TRUE; sc.twin = twin;
            S[c] = simulateOption(Mt, k.w, k.x0, 0, sc).demag;
            for (size_t m = 0; m < tmaxs.size(); ++m)
                R[m][c] = runLoop(Mt, k.w, k.x0, TS, tmaxs[m], DT_TRUE, twin, ident, engineDecider(k, E)).demag;
        }
        std::vector<size_t> idx(N); for (size_t i = 0; i < N; ++i) idx[i] = i;
        std::sort(idx.begin(), idx.end(), [&](size_t a, size_t b) { return S[a] > S[b]; });
        size_t W = N / 10;
        std::printf("[%s] worst set: %zu faults, short peak %.0f - %.0f A\n", cn.c_str(), W, S[idx[W - 1]], S[idx[0]]);
        auto line = [&](const char* name, const std::vector<double>& r) {
            double all = 0, ws = 0, wmin = 1e9, wpk = 0; int worse = 0;
            double mw = 0; for (size_t c = 0; c < N; ++c) { all += (S[c] - r[c]) / S[c]; if (r[c] > S[c] * 1.0001) ++worse; mw = std::max(mw, (r[c] - S[c]) / S[c]); }
            for (size_t j = 0; j < W; ++j) { size_t c = idx[j]; double cut = (S[c] - r[c]) / S[c]; ws += cut; wmin = std::min(wmin, cut); wpk = std::max(wpk, r[c]); }
            std::printf("  %-22s all: cut %6.2f %%, worse %3d (max %.2f %%) | worst set: mean cut %6.2f %%, min cut %6.2f %%, highest peak %6.0f A (short %6.0f A)\n",
                        name, 100 * all / N, worse, 100 * mw, 100 * ws / W, 100 * wmin, wpk, S[idx[0]]);
        };
        if (std::getenv("LIST")) for (size_t c = 0; c < N; ++c) { double cut = (S[c] - R[0][c]) / S[c];
            if (cut < 0.05) std::printf("    low-cut fault #%zu: %.0f rpm load %.1f mode %+d angle %3.0f | short %6.1f engine %6.1f cut %5.2f %%\n", c, cases[c].rpm, cases[c].load, (int)cases[c].mode, cases[c].thetaDeg, S[c], R[0][c], 100 * cut); }
        for (size_t m = 0; m < tmaxs.size(); ++m) { char nm[64]; std::snprintf(nm, 64, "engine tmax %3.0f us", tmaxs[m] * 1e6); line(nm, R[m]); }
        if (doRoll) {
            for (double tm : {100e-6, tlong}) {
                std::vector<double> RR(R[0]);   // only the worst set is recomputed; others copied (not reported in "all")
                #pragma omp parallel for schedule(dynamic)
                for (long j = 0; j < (long)W; ++j) {
                    size_t c = idx[j]; const Case& k = cases[c];
                    double twin = autoWindow(k.w, tlong + TS), tail = 1.1 * 2 * PI / k.w;
                    Decider d = [Mt, k, tail](const State& s, int applied) {
                        State p = s; int per = (int)std::lround(TS / DT_PRED);
                        for (int i = 0; i < per; ++i) step(Mt, k.w, p, stateGates(applied), DT_PRED);
                        return roll2(Mt, k.w, p, tail);
                    };
                    RR[c] = runLoop(Mt, k.w, k.x0, TS, tm, DT_TRUE, twin, ident, d).demag;
                }
                double ws = 0, wmin = 1e9, wpk = 0;
                for (size_t j = 0; j < W; ++j) { size_t c = idx[j]; double cut = (S[c] - RR[c]) / S[c]; ws += cut; wmin = std::min(wmin, cut); wpk = std::max(wpk, RR[c]); }
                std::printf("  roll2 tmax %3.0f us       worst set: mean cut %6.2f %%, min cut %6.2f %%, highest peak %6.0f A\n", tm * 1e6, 100 * ws / W, 100 * wmin, wpk);
            }
        }
        if (std::getenv("CAL") && !g_cal.empty()) { double a = 0, b = 0; for (auto& q : g_cal) { a += q.first; b += q.second; }
            { double m = b / g_cal.size(), v = 0, mn = 1e9, mx = 0; for (auto& q : g_cal) { v += (q.second - m) * (q.second - m); mn = std::min(mn, q.second); mx = std::max(mx, q.second); }
              double mg = a / g_cal.size(), vg = 0; for (auto& q : g_cal) vg += (q.first - mg) * (q.first - mg);
              std::printf("  Ich: mean %.1f sd %.1f range %.0f..%.0f | 1/g: mean L %.2f uH, g sd/mean %.2f\n", m, std::sqrt(v / g_cal.size()), mn, mx, 1e6 / mg, std::sqrt(vg / g_cal.size()) / mg); }
            std::printf("  estimator mean over all updates: g %.6g (L %.2f uH), Ich %.1f A (psi %.4f Wb) from %zu updates\n", a / g_cal.size(), 1e6 * g_cal.size() / a, b / g_cal.size(), (b / g_cal.size()) * g_cal.size() / a, g_cal.size()); g_cal.clear(); }
        std::printf("  worst 5 faults (rpm, load, mode, angle): ");
        for (size_t j = 0; j < 5; ++j) { const Case& k = cases[idx[j]]; std::printf("[%.0f %.1f %d %.0f°] ", k.rpm, k.load, (int)k.mode, k.thetaDeg); }
        std::printf("\n"); std::fflush(stdout);
    }
}
