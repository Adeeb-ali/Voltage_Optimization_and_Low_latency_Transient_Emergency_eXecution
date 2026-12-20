// Second motor: the published Formula Electric Vehicle PMSM of
//   M. Ibrahim, O. Jarg, R. Seppago, A. Rassolkin, "Performance Optimization of a High-Speed
//   Permanent Magnet Synchronous Motor Drive System for Formula Electric Vehicle Application",
//   Sensors 25(10):3156, 2025, doi:10.3390/s25103156, Table 1:
//   p = 5, Rs = 0.10087 ohm, Ld = 0.12 mH, Lq = 0.24 mH, psi_pm = 0.048 Wb, Nmax = 20,000 rpm,
//   Pmax = 35 kW, Tmax = 21 N m.
// Not given in the paper, so assumed here (same rules as the first motor):
//   DC link 550 V (Formula Student allows at most 600 V), engine limit 600 V, over-voltage count
//   above 620 V (same ratios to the DC link as 800 / 870 / 900 V of the first motor);
//   DC-link capacitance scaled with power so the stored energy per kW equals the first motor's
//   (150 uF x 800^2 / 350 kW) -> 32 uF (CFEV= to change); 2 % 5th-harmonic flux, 15 % q-axis
//   saturation at 2 x Imax, 1.2 V conduction drop; Imax set so the motor reaches Tmax = 21 N m.
// Speeds 10,000 / 15,000 / 20,000 rpm, loads 0.5 / 1.0, drive / brake, 36 angles: 432 faults.
// The 8 conditions scale with the motor (current deviation Imax/3 and Imax/5, unbalance 2 x Rs).
//
// Methods: short now; all off 20 us; freewheel then short by speed (2025) and stepwise
// two-phase short (2022), both tuned on training angles (offset 5 deg) of the nominal motor;
// the VOLTE engine (margin off) and the robust engine (3 models, margin J/1024), both with the
// nominal motor values (not told when the true motor changes). Same engine core as the FPGA.
//
// Writes ../results/fev_motor/summary.csv, ../results/fev_motor/<condition>.csv (every fault)
// and ../jupyter/volte2/volte_cases_fev.json (the same faults for the board).
// usage: motor_fev [cond...]
#include "study.hpp"
#include "mpc.hpp"
#include "../hls/src/engine_core.hpp"
#include <sys/stat.h>
using namespace volte;
static double envd(const char* n, double d) { const char* s = std::getenv(n); return s ? std::atof(s) : d; }



static const double TS = 1e-6, DT = 0.05e-6;
static const double TMAX = envd("TMAXUS", 100) * 1e-6;   // engine active window (board register ndec_max)
static const double VDC0 = 550.0, VLIM_E = 600.0, V_OVER = 620.0, PMAX = 35e3, TMAX_NM = 21.0;
static const double SPEEDS_FEV[3] = {10000, 15000, 20000};
static const int PW[4] = {729, 81, 9, 1};
static const int OFF = 8, TWO_PHASE[2] = {2, 6};

static int prefixOption(int state, int k) { int o = 0; for (int j = 0; j < k; ++j) o += state * PW[j]; return o; }
static int sector(double th) { double d = std::fmod(th * 180 / PI, 360.0); if (d < 0) d += 360; return (int)(d / 60.0) % 6; }

static MotorParams fevMotor(double Imax) {
    MotorParams m;
    m.p = 5; m.psi1 = 0.048; m.psi5 = 0.02 * 0.048; m.Ld = 0.12e-3; m.Lq = 0.24e-3; m.R = 0.10087;
    m.satK = 0.15; m.satI = 2 * Imax; m.Vdc0 = VDC0; m.C = envd("CFEV", 150e-6 * 800.0 * 800.0 / 350e3 * PMAX / (VDC0 * VDC0));
    m.vdrop = 1.2;
    return m;
}

// operating point with a current step fine enough for a small motor
static OpPoint opPoint(const MotorParams& m, double w, double T, double Imax) {
    double Vmax = 0.95 * m.Vdc0 / std::sqrt(3.0);
    OpPoint best{0, 0, T, false}; double bestI = 1e30;
    for (double id = 0; id >= -Imax; id -= Imax / 2000) {
        double k = 1.5 * m.p * (m.psi1 + (m.Ld - m.Lq) * id);
        if (std::fabs(k) < 1e-12) continue;
        double iq = T / k, I = std::hypot(id, iq);
        if (I > Imax) continue;
        double vd = m.R * id - w * m.Lq * iq, vq = m.R * iq + w * (m.Ld * id + m.psi1);
        if (std::hypot(vd, vq) > Vmax) continue;
        if (I < bestI) { bestI = I; best = {id, iq, T, true}; }
    }
    return best;
}
static double maxTq(const MotorParams& m, double w, double Imax) {
    double lo = 0, hi = std::min(TMAX_NM, PMAX / (w / m.p));
    if (opPoint(m, w, hi, Imax).ok) return hi;
    for (int i = 0; i < 40; ++i) { double mid = 0.5 * (lo + hi); (opPoint(m, w, mid, Imax).ok ? lo : hi) = mid; }
    return lo;
}

struct Cond { const char* name; double psiS, LS, RimbF, devF, ang; };
static const Cond CONDS[8] = {
    {"nominal", 1, 1, 0, 0, 0}, {"hot_magnets", 0.9, 1, 0, 0, 0}, {"L_minus20", 1, 0.8, 0, 0, 0},
    {"hot_and_L", 0.9, 0.8, 0, 0, 0}, {"unusual_currents", 1, 1, 0, 1.0 / 3, 0}, {"angle_error_3deg", 1, 1, 0, 0, 3},
    {"unbalanced", 1, 1, 2, 0, 0}, {"combined", 0.9, 0.9, 0, 0.2, 2}};

static std::vector<Case> cases(const MotorParams& nom, double Imax, const Cond& c, double offs, unsigned seed) {
    std::mt19937 rng(seed); std::uniform_real_distribution<double> U(-1, 1);
    std::vector<Case> out;
    for (int si = 0; si < 3; ++si) for (int li = 0; li < 2; ++li) for (int mi = 0; mi < 2; ++mi) {
        double w = rpm2w(SPEEDS_FEV[si], nom.p), load = li ? 1.0 : 0.5, mode = mi ? -1 : 1;
        OpPoint op = opPoint(nom, w, mode * load * maxTq(nom, w, Imax), Imax);
        for (int a = 0; a < 36; ++a) {
            Case k; k.rpm = SPEEDS_FEV[si]; k.w = w; k.load = load; k.mode = mode; k.thetaDeg = a * 10 + offs;
            k.Tcmd = op.T;
            double id = op.id, iq = op.iq;
            if (c.devF > 0) { double r, s; do { r = U(rng); s = U(rng); } while (r * r + s * s > 1); id += c.devF * Imax * r; iq += c.devF * Imax * s; }
            double th = k.thetaDeg * PI / 180;
            k.x0 = State{id, iq, th, VDC0}; k.meas = k.x0;
            if (c.ang > 0) {
                double e = U(rng) * c.ang * PI / 180, ia[3]; dq_to_abc(id, iq, th, ia);
                k.meas.theta = th + e; abc_to_dq(ia, k.meas.theta, k.meas.id, k.meas.iq);
            }
            out.push_back(k);
        }
    }
    return out;
}

int main(int argc, char** argv) {
    std::vector<std::string> want; for (int i = 1; i < argc; ++i) want.push_back(argv[i]);
    // Imax so that the motor just reaches its published 21 N m at low speed
    double Imax = 20; { MotorParams t = fevMotor(100); for (; Imax < 300; Imax += 0.5) if (maxTq(t, rpm2w(1000, 5), Imax) >= TMAX_NM - 1e-6) break; }
    const MotorParams NOM = fevMotor(Imax);
    const double L0 = NOM.Ld * envd("ENGL", 1.0), PSI0 = NOM.psi1, HYST = 0.1;  // engine L: Ld (ENGL= scales it)
    std::printf("Formula EV PMSM (Sensors 2025): Imax %.1f A for 21 N m, C %.1f uF, Vdc %.0f V, engine limit %.0f V\n",
                Imax, NOM.C * 1e6, VDC0, VLIM_E);

    mkdir("../results/fev_motor", 0755);
    auto window = [](double w) { return autoWindow(w, TMAX + TS); };
    auto cost = [](const Result& r) { return r.vmax > V_OVER ? 1e9 : r.demag; };
    SimCfg sc0; sc0.dt = DT;

    // tune the two published reactions on the training angles of the nominal motor
    auto tr = cases(NOM, Imax, CONDS[0], 5.0, 1234u);
    int kSpeed[3], optStep[3][6];
    {
        std::vector<std::array<double, 15>> R(tr.size());
        #pragma omp parallel for schedule(dynamic)
        for (long c = 0; c < (long)tr.size(); ++c) {
            SimCfg sc = sc0; sc.twin = window(tr[c].w);
            for (int k = 0; k <= 4; ++k) R[c][k] = cost(simulateOption(NOM, tr[c].w, tr[c].x0, prefixOption(OFF, k), sc));
            for (int s = 0; s < 2; ++s) for (int k = 1; k <= 4; ++k) R[c][5 + s * 5 + k] = cost(simulateOption(NOM, tr[c].w, tr[c].x0, prefixOption(TWO_PHASE[s], k), sc));
            R[c][5] = R[c][10] = R[c][0];
        }
        for (int si = 0; si < 3; ++si) {
            double best = 1e300; kSpeed[si] = 0;
            for (int k = 0; k <= 4; ++k) { double s = 0; for (size_t c = 0; c < tr.size(); ++c) if (tr[c].rpm == SPEEDS_FEV[si]) s += R[c][k]; if (s < best) { best = s; kSpeed[si] = k; } }
            for (int sec = 0; sec < 6; ++sec) {
                double b = 1e300; optStep[si][sec] = 0;
                for (int s = 0; s < 2; ++s) for (int k = 0; k <= 4; ++k) {
                    double sum = 0; for (size_t c = 0; c < tr.size(); ++c) if (tr[c].rpm == SPEEDS_FEV[si] && sector(tr[c].meas.theta) == sec) sum += R[c][5 + s * 5 + k];
                    if (sum < b) { b = sum; optStep[si][sec] = prefixOption(TWO_PHASE[s], k); }
                }
            }
        }
        std::printf("speed threshold: freewheel %d / %d / %d us at 10k / 15k / 20k rpm\n", 5 * kSpeed[0], 5 * kSpeed[1], 5 * kSpeed[2]);
    }

    const char* MN[6] = {"short now", "all off 20 us", "freewheel then short by speed (2025)", "stepwise two-phase short (2022)",
                         "VOLTE engine", "VOLTE robust engine"};
    FILE* sum = std::fopen("../results/fev_motor/summary.csv", "w");
    std::fprintf(sum, "condition,method,cut_percent,faults_worse_than_short,max_worse_percent,faults_over_%.0fV,max_vdc_V\n", V_OVER);
    FILE* js = std::fopen("../jupyter/volte2/volte_cases_fev.json", "w");
    std::fprintf(js, "{\n \"motor_name\": \"Formula EV PMSM, Ibrahim et al., Sensors 25(10):3156, 2025 (doi:10.3390/s25103156)\",\n"
                     " \"Ts\": 1e-6, \"tmax\": 1e-4, \"vlim_engine\": %.1f, \"hyst\": %.2f,\n \"conditions\": [\n", VLIM_E, HYST);
    bool firstC = true;

    for (const Cond& cd : CONDS) {
        if (!want.empty() && std::find(want.begin(), want.end(), cd.name) == want.end()) continue;
        MotorParams Mt = NOM; Mt.psi1 *= cd.psiS; Mt.psi5 *= cd.psiS; Mt.Ld *= cd.LS; Mt.Lq *= cd.LS; Mt.Rimb = cd.RimbF * NOM.R;
        auto ks = cases(NOM, Imax, cd, 0.0, 777u);
        size_t N = ks.size();
        std::vector<std::array<Result, 6>> R(N);
        #pragma omp parallel for schedule(dynamic)
        for (long c = 0; c < (long)N; ++c) {
            const Case& k = ks[c];
            SimCfg sc = sc0; sc.twin = window(k.w);
            int si = k.rpm < 12500 ? 0 : (k.rpm < 17500 ? 1 : 2);
            R[c][0] = simulateOption(Mt, k.w, k.x0, 0, sc);
            R[c][1] = simulateOption(Mt, k.w, k.x0, prefixOption(OFF, 4), sc);
            R[c][2] = simulateOption(Mt, k.w, k.x0, prefixOption(OFF, kSpeed[si]), sc);
            R[c][3] = simulateOption(Mt, k.w, k.x0, optStep[si][sector(k.meas.theta)], sc);
            double h = TS / 2;
            volte_hw::EngParams<double> P;
            P.kL = h / L0; P.kLR = h * NOM.R / L0; P.Ich = PSI0 / L0; P.ewl = k.w * PSI0; P.kC = h / NOM.C;
            P.cr = std::cos(k.w * h); P.sr = std::sin(k.w * h); P.vlim = VLIM_E; P.hyst = HYST; P.eps = 0.5;
            volte_hw::EngParams<double> Pr = P; Pr.relShift = 10;
            volte_hw::RobustParams<double> Rb; Rb.nmod = 3;
            Rb.Ich1 = P.Ich / 0.8; Rb.aL = 1 / 0.8; Rb.Ich2 = P.Ich * 0.9; Rb.kd2 = P.kL * (0.9 * P.ewl - P.ewl);
            double dth = k.meas.theta - k.x0.theta;
            auto meas = [dth](const State& s) {
                if (dth == 0) return s;
                double ia[3]; dq_to_abc(s.id, s.iq, s.theta, ia);
                State m = s; m.theta = s.theta + dth; abc_to_dq(ia, m.theta, m.id, m.iq); return m;
            };
            auto toHw = [](const State& s) {
                double ia[3]; dq_to_abc(s.id, s.iq, s.theta, ia);
                return volte_hw::EngState<double>{ia[0], ia[1], ia[2], std::cos(s.theta), std::sin(s.theta), s.vdc};
            };
            auto dec = [&](const State& s, int a) { return volte_hw::decide<double, 2>(P, toHw(s), a); };
            auto decR = [&](const State& s, int a) { return volte_hw::decideRobust<double, 2>(Pr, Rb, toHw(s), a); };
            R[c][4] = runLoop(Mt, k.w, k.x0, TS, TMAX, DT, window(k.w), meas, dec);
            R[c][5] = runLoop(Mt, k.w, k.x0, TS, TMAX, DT, window(k.w), meas, decR);
        }
        // per-fault CSV
        std::string fn = std::string("../results/fev_motor/") + cd.name + ".csv";
        FILE* f = std::fopen(fn.c_str(), "w");
        std::fprintf(f, "fault,rpm,load,mode,theta_deg,id0_A,iq0_A");
        const char* SN[6] = {"short", "alloff20", "freewheel_speed", "stepwise", "volte", "volte_robust"};
        for (int m = 0; m < 6; ++m) std::fprintf(f, ",%s_peak_A,%s_vmax_V", SN[m], SN[m]);
        std::fprintf(f, ",volte_cut_percent,robust_cut_percent\n");
        for (size_t c = 0; c < N; ++c) {
            const Case& k = ks[c];
            std::fprintf(f, "%zu,%.0f,%.1f,%s,%.0f,%.3f,%.3f", c, k.rpm, k.load, k.mode > 0 ? "drive" : "brake", k.thetaDeg, k.x0.id, k.x0.iq);
            for (int m = 0; m < 6; ++m) std::fprintf(f, ",%.3f,%.2f", R[c][m].demag, R[c][m].vmax);
            double s = R[c][0].demag;
            std::fprintf(f, ",%.3f,%.3f\n", 100 * (s - R[c][4].demag) / s, 100 * (s - R[c][5].demag) / s);
        }
        std::fclose(f);
        // summary
        for (int m = 0; m < 6; ++m) {
            double cut = 0, mw = 0, vmax = 0; int worse = 0, over = 0;
            for (size_t c = 0; c < N; ++c) {
                double s = R[c][0].demag, d = R[c][m].demag;
                cut += (s - d) / s; vmax = std::max(vmax, R[c][m].vmax);
                if (d > s * 1.0001) { ++worse; mw = std::max(mw, (d - s) / s); }
                if (R[c][m].vmax > V_OVER) ++over;
            }
            std::printf("%-18s %-38s %7.2f%% %5d (max %5.2f%%) over %dV: %3d  Vmax %6.1f\n", cd.name, MN[m], 100 * cut / N, worse, 100 * mw, (int)V_OVER, over, vmax);
            std::fprintf(sum, "%s,%s,%.2f,%d,%.2f,%d,%.1f\n", cd.name, MN[m], 100 * cut / N, worse, 100 * mw, over, vmax);
        }
        std::fflush(stdout); std::fflush(sum);
        // board export (engine not told: engine_L / engine_psi = nominal)
        std::fprintf(js, "%s  {\"name\": \"%s\", \"engine_L\": %.6e, \"engine_psi\": %.6e, \"nominal_L\": %.6e, \"nominal_psi\": %.6e,"
                         " \"vlim_engine\": %.1f, \"hyst\": %.2f,\n"
                         "   \"motor\": {\"psi1\": %.6e, \"psi5\": %.6e, \"Ld\": %.6e, \"Lq\": %.6e, \"R\": %.6e, \"satK\": %.6e, \"satI\": %.6e, \"Rimb\": %.6e, \"C\": %.6e, \"vdrop\": %.6e, \"engine_R\": %.6e, \"engine_C\": %.6e},\n"
                         "   \"cases\": [\n", firstC ? "" : ",\n", cd.name, L0, PSI0, L0, PSI0, VLIM_E, HYST,
                     Mt.psi1, Mt.psi5, Mt.Ld, Mt.Lq, Mt.R, Mt.satK, Mt.satI, Mt.Rimb, Mt.C, Mt.vdrop, NOM.R, NOM.C);
        firstC = false;
        for (size_t c = 0; c < N; ++c) {
            const Case& k = ks[c];
            std::fprintf(js, "    {\"rpm\": %.0f, \"w\": %.6f, \"load\": %.2f, \"mode\": %.0f, \"theta\": %.8f, \"theta_meas\": %.8f, \"id0\": %.6f, \"iq0\": %.6f, \"vdc0\": %.3f, \"table_opt\": 0, \"twin\": %.6e, \"ref_short\": %.3f, \"ref_engine\": %.3f, \"ref_robust\": %.3f, \"ref_engine_vmax\": %.3f}%s\n",
                         k.rpm, k.w, k.load, k.mode, k.x0.theta, k.meas.theta, k.x0.id, k.x0.iq, k.x0.vdc, window(k.w),
                         R[c][0].demag, R[c][4].demag, R[c][5].demag, R[c][4].vmax, c + 1 < N ? "," : "");
        }
        std::fprintf(js, "   ]}");
    }
    std::fprintf(js, "\n ]\n}\n");
    std::fclose(js); std::fclose(sum);
}
