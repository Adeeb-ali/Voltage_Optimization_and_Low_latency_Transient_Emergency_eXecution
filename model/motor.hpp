// VOLTE - reference ("virtual motor") and engine motor models.
// PMSM + 2-level inverter with one switch stuck ON (phase A top), diode logic,
// floating-phase handling, DC-link capacitor with battery disconnected.
//
// Sign convention: phase current i_k > 0 flows from the inverter INTO the motor.
// Leg gate codes: 0 = top ON, 1 = bottom ON, 2 = both OFF (diodes decide).
#pragma once
#include <cmath>
#include <algorithm>
#include <cstdint>

namespace volte {

constexpr double PI = 3.14159265358979323846;

struct MotorParams {
    // electrical machine
    int    p      = 4;        // pole pairs (assumed)
    double psi1   = 0.024;    // PM flux linkage, Wb (fundamental)
    double psi5   = 0.0;      // 5th harmonic phase flux, Wb (detailed model only)
    double Ld     = 40e-6;    // H
    double Lq     = 40e-6;    // H
    double R      = 0.005;    // ohm
    double satK   = 0.0;      // q-axis saturation: Lq_eff = Lq*(1 - satK*min(1,(iq/satI)^2))
    double satI   = 1500.0;
    double Rimb   = 0.0;      // extra resistance in phase C (unbalance, damaged winding)
    // inverter / DC link
    double Vdc0   = 800.0;    // V
    double C      = 150e-6;   // F (battery contactor open after fault: worst case)
    double vdrop  = 0.0;      // diode / switch conduction drop, V (detailed model only)
};

// Detailed "virtual motor" used as the truth reference.
inline MotorParams referenceParams() {
    MotorParams m;
    m.psi5 = 0.02 * 0.024;   // 2 % 5th-harmonic flux
    m.Ld = 38e-6; m.Lq = 46e-6;  // saliency
    m.satK = 0.15;               // q-axis saturation
    m.vdrop = 1.2;
    return m;
}

// Simple model used inside the shutdown engine (what the FPGA predicts with).
inline MotorParams engineParams() {
    MotorParams m;
    m.Ld = 40e-6; m.Lq = 44e-6;  // nominal, slightly wrong on purpose
    return m;
}

struct State {
    double id, iq;   // A
    double theta;    // electrical angle, rad
    double vdc;      // V
};

struct Gates { uint8_t leg[3]; };   // per phase: 0 top, 1 bottom, 2 off

// ---------------------------------------------------------------- helpers
inline void dq_to_abc(double id, double iq, double th, double* i) {
    for (int k = 0; k < 3; ++k) {
        double a = th - k * 2.0 * PI / 3.0;
        i[k] = id * std::cos(a) - iq * std::sin(a);
    }
}
inline void abc_to_dq(const double* x, double th, double& d, double& q) {
    double al = (2.0 / 3.0) * (x[0] - 0.5 * x[1] - 0.5 * x[2]);
    double be = (1.0 / std::sqrt(3.0)) * (x[1] - x[2]);
    double c = std::cos(th), s = std::sin(th);
    d = al * c + be * s;
    q = -al * s + be * c;
}

// d(id,iq)/dt given phase voltages (to DC minus), state, speed.
inline void deriv(const MotorParams& m, double w, const State& x, const double* vabc,
                  const double* iabc, double& did, double& diq) {
    double v2[3] = {vabc[0], vabc[1], vabc[2]};
    if (m.Rimb != 0.0) v2[2] -= m.Rimb * iabc[2];      // extra drop in phase C
    double vd, vq;
    abc_to_dq(v2, x.theta, vd, vq);
    double Lq = m.Lq;
    if (m.satK > 0) {
        double r = x.iq / m.satI; r = r * r; if (r > 1) r = 1;
        Lq *= (1.0 - m.satK * r);
    }
    double s6 = std::sin(6 * x.theta), c6 = std::cos(6 * x.theta);
    double psid_pm = m.psi1 + m.psi5 * c6;
    double psiq_pm = m.psi5 * s6;
    double dpsid = -6 * w * m.psi5 * s6;
    double dpsiq = 6 * w * m.psi5 * c6;
    did = (vd - m.R * x.id + w * (Lq * x.iq + psiq_pm) - dpsid) / m.Ld;
    diq = (vq - m.R * x.iq - w * (m.Ld * x.id + psid_pm) - dpsiq) / Lq;
}

// Phase current derivative for phase k from d/q derivatives.
inline double dik(double id, double iq, double did, double diq, double th, double w, int k) {
    double a = th - k * 2.0 * PI / 3.0;
    double c = std::cos(a), s = std::sin(a);
    return did * c - diq * s - w * (id * s + iq * c);
}

// Resolve leg voltages for the gate pattern + diode states.
// mode[k]: 0 clamped by gate/diode with fixed voltage, 1 floating (i_k == 0).
// Returns phase voltages in v[] (floating legs get their self-consistent voltage).
inline void resolve(const MotorParams& m, double w, const State& x, const Gates& g,
                    const double* ia, double* v, bool* floating) {
    const double eps = 1e-6;
    int  clampDir[3];   // for off legs: +1 tied to top (DC+), -1 tied to bottom, 0 floating
    for (int k = 0; k < 3; ++k) {
        floating[k] = false;
        if (g.leg[k] == 0) { v[k] = x.vdc - (ia[k] > 0 ? m.vdrop : -m.vdrop); clampDir[k] = 1; }
        else if (g.leg[k] == 1) { v[k] = (ia[k] > 0 ? -m.vdrop : m.vdrop); clampDir[k] = -1; }
        else {
            if (ia[k] > eps)      { v[k] = -m.vdrop;          clampDir[k] = -1; }  // bottom diode
            else if (ia[k] < -eps){ v[k] = x.vdc + m.vdrop;   clampDir[k] = 1; }   // top diode
            else                  { v[k] = 0; clampDir[k] = 0; floating[k] = true; }
        }
    }
    // Active-set iteration: floating legs whose required voltage leaves [0,Vdc] conduct.
    for (int it = 0; it < 4; ++it) {
        int nf = floating[0] + floating[1] + floating[2];
        if (nf == 0) return;
        bool changed = false;
        if (nf == 1) {
            int k = floating[0] ? 0 : (floating[1] ? 1 : 2);
            // di_k/dt is affine in v_k: solve di_k/dt = 0
            double did0, diq0, did1, diq1;
            v[k] = 0;    deriv(m, w, x, v, ia, did0, diq0);
            double f0 = dik(x.id, x.iq, did0, diq0, x.theta, w, k);
            v[k] = 1.0;  deriv(m, w, x, v, ia, did1, diq1);
            double f1 = dik(x.id, x.iq, did1, diq1, x.theta, w, k);
            double vk = -f0 / (f1 - f0);
            if (vk > x.vdc + m.vdrop) { v[k] = x.vdc + m.vdrop; floating[k] = false; changed = true; }
            else if (vk < -m.vdrop)   { v[k] = -m.vdrop;        floating[k] = false; changed = true; }
            else v[k] = vk;
        } else {
            // >=2 floating legs => all currents are zero. Open-circuit: v_k - vn = e_k.
            double e[3];
            for (int k = 0; k < 3; ++k) {
                double a = x.theta - k * 2.0 * PI / 3.0;
                // back-emf of phase k (fundamental + 5th), d(psi_pm_k)/dt
                e[k] = -w * m.psi1 * std::sin(a) - 5 * w * m.psi5 * std::sin(5 * a);
            }
            if (nf == 2) {
                int j = !floating[0] ? 0 : (!floating[1] ? 1 : 2);
                double vn = v[j] - e[j];
                for (int k = 0; k < 3; ++k) if (floating[k]) {
                    double vk = vn + e[k];
                    if (vk > x.vdc)      { v[k] = x.vdc + m.vdrop; floating[k] = false; changed = true; }
                    else if (vk < 0)     { v[k] = -m.vdrop;        floating[k] = false; changed = true; }
                    else v[k] = vk;
                }
                if (changed) { // a pair now conducts; keep both clamped (currents start from 0)
                    return;
                }
            } else { // all three floating
                int kmax = 0, kmin = 0;
                for (int k = 1; k < 3; ++k) { if (e[k] > e[kmax]) kmax = k; if (e[k] < e[kmin]) kmin = k; }
                if (e[kmax] - e[kmin] > x.vdc) {
                    v[kmax] = x.vdc + m.vdrop; v[kmin] = -m.vdrop;
                    floating[kmax] = floating[kmin] = false; changed = true;
                } else {
                    for (int k = 0; k < 3; ++k) v[k] = 0.5 * x.vdc + e[k];
                    return;
                }
            }
        }
        if (!changed) return;
    }
}

struct StepOut { double idc; };

// One Heun step. Gates constant during the step.
inline void step(const MotorParams& m, double w, State& x, const Gates& g, double dt) {
    double ia[3]; dq_to_abc(x.id, x.iq, x.theta, ia);
    double v[3]; bool fl[3];
    resolve(m, w, x, g, ia, v, fl);
    // DC current drawn from DC+ by legs tied to top
    auto idc_of = [&](const double* i, const double* vv) {
        double s = 0;
        for (int k = 0; k < 3; ++k) if (!fl[k] && vv[k] > 0.5 * x.vdc) s += i[k];
        return s;
    };
    double did1, diq1; deriv(m, w, x, v, ia, did1, diq1);
    double idc1 = idc_of(ia, v);
    State y = x;
    y.id += dt * did1; y.iq += dt * diq1; y.theta += w * dt; y.vdc -= dt * idc1 / m.C;
    double ib[3]; dq_to_abc(y.id, y.iq, y.theta, ib);
    double did2, diq2; deriv(m, w, y, v, ib, did2, diq2);
    double idc2 = idc_of(ib, v);
    x.id += 0.5 * dt * (did1 + did2);
    x.iq += 0.5 * dt * (diq1 + diq2);
    x.theta += w * dt;
    x.vdc -= 0.5 * dt * (idc1 + idc2) / m.C;
    // diode turn-off: an OFF leg whose current crossed zero becomes floating (i_k := 0)
    double ic[3]; dq_to_abc(x.id, x.iq, x.theta, ic);
    int nz = 0; int zk[3];
    for (int k = 0; k < 3; ++k) {
        bool off = (g.leg[k] == 2);
        if (off && !fl[k] && (ia[k] * ic[k] < 0 || std::fabs(ic[k]) < 1e-6)) zk[nz++] = k;
        if (off && fl[k]) zk[nz++] = k;   // stays floating unless resolve() clamped it
    }
    if (nz >= 2) { x.id = 0; x.iq = 0; }
    else if (nz == 1) {
        int k = zk[0];
        // orthogonal projection onto i_k = 0 (keeps sum = 0)
        double i2[3] = {ic[0], ic[1], ic[2]};
        double o1 = (k + 1) % 3, o2 = (k + 2) % 3;
        double d = 0.5 * (i2[(int)o1] - i2[(int)o2]);
        i2[k] = 0; i2[(int)o1] = d; i2[(int)o2] = -d;
        abc_to_dq(i2, x.theta, x.id, x.iq);
    }
}

// ---------------------------------------------------------------- options
// An option = 4 segments, each one of 9 states of the healthy legs B and C
// (phase A top is stuck ON; A bottom must never be turned on => shoot-through).
// state s: B = s/3, C = s%3 (0 top, 1 bottom, 2 off). Then upper ASC forever.
constexpr int NSEG = 4;
constexpr int NSTATE = 9;
constexpr int NOPT = 6561;   // 9^4
inline Gates stateGates(int s) { return Gates{{0, (uint8_t)(s / 3), (uint8_t)(s % 3)}}; }
inline int optSeg(int opt, int j) { // j = 0 first segment
    static const int pw[4] = {729, 81, 9, 1};
    return (opt / pw[j]) % 9;
}
const Gates ASC = Gates{{0, 0, 0}};   // upper active short circuit (A top stuck + B,C top)

struct Result { double demag; double ipk; double vmax; };

struct SimCfg {
    double dt      = 0.05e-6;
    double tseg    = 5e-6;
    double tlat    = 0.0;     // decision latency: ASC applied until the option starts
    double twin    = 0.0;     // total window; 0 => auto
};

inline double autoWindow(double w, double tstart) {
    double Te = 2 * PI / w;
    return std::max(tstart + 1.25 * Te, 300e-6);
}

// Simulate a gate schedule given as a function of time; tracks the harm metrics.
template <class GateFn>
inline Result simulate(const MotorParams& m, double w, State x, GateFn gates, double twin, double dt) {
    Result r{std::max(0.0, -x.id), 0, x.vdc};
    int n = (int)std::lround(twin / dt);
    for (int i = 0; i < n; ++i) {
        double t = i * dt;
        step(m, w, x, gates(t), dt);
        r.demag = std::max(r.demag, -x.id);
        double ia[3]; dq_to_abc(x.id, x.iq, x.theta, ia);
        for (int k = 0; k < 3; ++k) r.ipk = std::max(r.ipk, std::fabs(ia[k]));
        r.vmax = std::max(r.vmax, x.vdc);
    }
    return r;
}

inline Result simulateOption(const MotorParams& m, double w, const State& x0, int opt,
                             const SimCfg& c) {
    double tstart = c.tlat;
    double twin = c.twin > 0 ? c.twin : autoWindow(w, tstart + NSEG * c.tseg);
    auto gf = [&](double t) -> Gates {
        if (t < tstart) return ASC;
        int j = (int)((t - tstart) / c.tseg);
        if (j >= NSEG) return ASC;
        return stateGates(optSeg(opt, j));
    };
    return simulate(m, w, x0, gf, twin, c.dt);
}

// ---------------------------------------------------------------- operating point
// Steady-state (id,iq) for torque T at speed w (MTPA / flux weakening, min |I|).
struct OpPoint { double id, iq, T; bool ok; };
inline OpPoint operatingPoint(const MotorParams& m, double w, double T, double Imax = 750.0) {
    double Vmax = 0.95 * m.Vdc0 / std::sqrt(3.0);
    OpPoint best{0, 0, T, false}; double bestI = 1e30;
    for (double id = 0; id >= -Imax; id -= 1.0) {
        double k = 1.5 * m.p * (m.psi1 + (m.Ld - m.Lq) * id);
        if (std::fabs(k) < 1e-9) continue;
        double iq = T / k;
        double I = std::hypot(id, iq);
        if (I > Imax) continue;
        double vd = m.R * id - w * m.Lq * iq;
        double vq = m.R * iq + w * (m.Ld * id + m.psi1);
        if (std::hypot(vd, vq) > Vmax) continue;
        if (I < bestI) { bestI = I; best = {id, iq, T, true}; }
    }
    return best;
}
inline double maxTorque(const MotorParams& m, double w, double Pmax = 350e3, double Imax = 750.0) {
    double Tp = Pmax / (w / m.p);
    double lo = 0, hi = Tp;
    if (operatingPoint(m, w, hi, Imax).ok) return hi;
    for (int i = 0; i < 40; ++i) {
        double mid = 0.5 * (lo + hi);
        if (operatingPoint(m, w, mid, Imax).ok) lo = mid; else hi = mid;
    }
    return lo;
}

inline double rpm2w(double rpm, int p) { return rpm / 60.0 * 2 * PI * p; }

} // namespace volte
