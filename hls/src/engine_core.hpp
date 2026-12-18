// VOLTE engine core - shared by the C++ study (T = double) and HLS (T = ap_fixed).
//
// Closed-loop flux-steering shutdown engine. Every decision period Ts it:
//   1. predicts the measured state to the end of the current period (compute delay),
//   2. predicts each legal leg state for one period (9 or 18, depending on the fault),
//   3. scores each by the peak demagnetising current it implies if the motor were
//      shorted afterwards: J = max(peak -id during the period, Ich + |psi/L|)
//      (after an active short the stator flux rotates on a circle),
//   4. rejects states that push the DC link above vlim, and applies the best one
//      (staying in the short unless the gain beats a small hysteresis).
//
// Model: non-salient PMSM in phase variables, Euler steps, isolated neutral,
// closed-form diode / floating-phase logic.
// Faults: 0 = phase-A top switch stuck ON  (A clamped to DC+, 9 states of B/C, short = upper ASC)
//         1 = phase-A top switch stuck OFF (A bottom or off, 18 states, short = lower ASC)
// Units: A, V. psi/L is expressed in amps (Ich = psi_pm / L).
#pragma once

#ifndef VOLTE_SQRT
#include <cmath>
#define VOLTE_SQRT(a, b) std::sqrt((a) * (a) + (b) * (b))
#endif

namespace volte_hw {

// T: currents/voltages, TC: unit-range coefficients (cos/sin), TK: small gains
template <class T, class TC = T, class TK = T>
struct EngParams {
    TK kL;     // h / L            (A per V per sub-step)
    TK kLR;    // h * R / L        (per sub-step)
    T  Ich;    // psi_pm / L       (A)
    T  ewl;    // w * psi_pm       (V, back-emf amplitude)
    TK kC;     // h / C            (V per A per sub-step)
    TC cr, sr; // cos/sin of w*h   (rotation per sub-step)
    T  vlim;   // DC-link limit used by the engine (V)
    T  hyst;   // A
    T  eps;    // zero-current threshold (A)
    int fault = 0;   // 0 top stuck ON, 1 top stuck OFF
    int relShift = 0;   // leave the short only if the gain also beats J(short) / 2^relShift (0 = off)
};

template <class T>
inline T shiftDown(T a, int n) { return a >> n; }
inline double shiftDown(double a, int n) { return std::ldexp(a, -n); }

// Margin a candidate must beat the short by: max(hysteresis, J(short) / 2^relShift).
// relShift 9 = 0.195 % of the short's predicted peak (a shift, no multiplier).
template <class T, class TC, class TK>
inline T shortMargin(const EngParams<T, TC, TK>& P, T j0) {
#pragma HLS INLINE
    T rm = P.relShift ? shiftDown(j0, P.relShift) : T(0);
    return rm > P.hyst ? rm : P.hyst;
}

template <class T, class TC = T>
struct EngState {
    T ia, ib, ic;  // phase currents (A), sum = 0
    TC c, s;       // cos/sin of electrical angle
    T vdc;         // DC-link voltage
};

// leg code of healthy legs for state st (0..8): B = st/3, C = st%3; 0 top, 1 bottom, 2 off
inline int legB(int st) { return st / 3; }
inline int legC(int st) { return st % 3; }

// Leg codes for any fault. State 0 is always the active short of that fault.
//   fault 0: A = top (stuck ON);  B = st/3, C = st%3
//   fault 1: A = bottom for st < 9, off for st >= 9; B, C ordered bottom, top, off
inline int numStates(int fault) { return fault == 0 ? 9 : 18; }
inline void legsOf(int fault, int st, int& la, int& lb, int& lc) {
    if (fault == 0) { la = 0; lb = st / 3; lc = st % 3; return; }
    static const int ORD[3] = {1, 0, 2};
    la = st < 9 ? 1 : 2;
    lb = ORD[(st % 9) / 3];
    lc = ORD[st % 3];
}

template <class T>
inline T tmin(T a, T b) { return a < b ? a : b; }
template <class T>
inline T tmax(T a, T b) { return a > b ? a : b; }

// Candidate-independent part of one sub-step: the rotor angle and the back-emf do not
// depend on the switch state, so hardware computes them once and shares them by all
// 9 candidates (and the compute-delay prediction). e = back-emf at the start of the
// sub-step, (c, s) = angle at its end.
// kx / kn / span: phases of the largest and smallest back-emf and their difference
// (used when all three legs float).
template <class T, class TC>
struct AngleStep { T e[3]; TC c, s; int kx, kn; T span; };

template <class T, class TC, class TK>
inline AngleStep<T, TC> angleStep(const EngParams<T, TC, TK>& P, TC c, TC s) {
#pragma HLS INLINE
    // back-emf of each phase: e_k = -ewl * sin(theta - k*120deg)
    const TC K3c = TC(0.86602540378443864676);
    TC sb = TC(-s * TC(0.5) - c * K3c);
    TC sc = TC(-s * TC(0.5) + c * K3c);
    AngleStep<T, TC> a;
    a.e[0] = T(-(P.ewl * s));
    a.e[1] = T(-(P.ewl * sb));
    a.e[2] = T(-(P.ewl * sc));
    a.c = TC(c * P.cr - s * P.sr);
    a.s = TC(s * P.cr + c * P.sr);
    a.kx = 0; a.kn = 0;
    for (int k = 1; k < 3; ++k) {
#pragma HLS UNROLL
        if (a.e[k] > a.e[a.kx]) a.kx = k;
        if (a.e[k] < a.e[a.kn]) a.kn = k;
    }
    a.span = T(a.e[a.kx] - a.e[a.kn]);
    return a;
}

// One Euler sub-step with the angle part given. la / lb / lc = leg codes of A / B / C
// (0 top, 1 bottom, 2 off). pk tracks max(-id). Any leg may float (zero current).
// With la = 0 (phase A clamped to DC+) every operation is the same as the 9-state form.
template <class T, class TC, class TK>
inline void subStepA3(const EngParams<T, TC, TK>& P, EngState<T, TC>& x, int la, int lb, int lc, T& pk,
                      const AngleStep<T, TC>& A) {
#pragma HLS INLINE
    const T ZERO = T(0);
    T i[3] = {x.ia, x.ib, x.ic};
    T e[3] = {A.e[0], A.e[1], A.e[2]};
    int code[3] = {la, lb, lc};
    T v[3];
    bool fl[3];
    for (int k = 0; k < 3; ++k) {
#pragma HLS UNROLL
        fl[k] = false;
        if (code[k] == 0) v[k] = x.vdc;
        else if (code[k] == 1) v[k] = ZERO;
        else if (i[k] > P.eps) v[k] = ZERO;          // bottom diode
        else if (i[k] < -P.eps) v[k] = x.vdc;        // top diode
        else { v[k] = ZERO; fl[k] = true; }
    }
    // The three-floating and two-floating cases exclude each other, so both are worked out
    // from the initial leg voltages side by side and merged (shorter hardware path).
    const int n0 = (int)fl[0] + (int)fl[1] + (int)fl[2];
    // all three legs floating: the pair with the largest back-emf difference conducts
    // once that difference exceeds the DC link
    const bool c3 = (n0 == 3) && (A.span > x.vdc);
    // two floating legs, leg j clamped: open circuit, currents zero
    T v2[3] = {v[0], v[1], v[2]};
    bool f2[3] = {fl[0], fl[1], fl[2]};
    {
        int j = !fl[0] ? 0 : (!fl[1] ? 1 : 2);
        int p = j == 0 ? 1 : 0, q = j == 2 ? 1 : 2;   // the floating legs, p < q
        T vn = v[j] - e[j];
        T vpq = vn + e[p], vqq = vn + e[q];
        bool cp = (vpq > x.vdc) || (vpq < ZERO);
        bool cq = (vqq > x.vdc) || (vqq < ZERO);
        if (cp) { v2[p] = vpq > x.vdc ? x.vdc : ZERO; f2[p] = false; }
        if (cq) { v2[q] = vqq > x.vdc ? x.vdc : ZERO; f2[q] = false; }
        if (!cp && !cq) { v2[p] = vpq; v2[q] = vqq; }
    }
    for (int k = 0; k < 3; ++k) {
#pragma HLS UNROLL
        if (c3 && k == A.kx) { v[k] = x.vdc; fl[k] = false; }
        else if (c3 && k == A.kn) { v[k] = ZERO; fl[k] = false; }
        else if (n0 == 2) { v[k] = v2[k]; fl[k] = f2[k]; }
    }
    // exactly one floating leg k: required voltage (v_j+v_l)/2 + 1.5 e_k
    // (at most one leg qualifies, so all three are checked on a copy, in parallel)
    const T vs[3] = {v[0], v[1], v[2]};
    const bool fs[3] = {fl[0], fl[1], fl[2]};
    for (int k = 0; k < 3; ++k) {
#pragma HLS UNROLL
        int j = k == 0 ? 1 : 0, l = k == 2 ? 1 : 2;
        bool only = fs[k] && !fs[j] && !fs[l];
        if (only) {
            T vq = (vs[j] + vs[l]) * T(0.5) + e[k] * T(1.5);
            if (vq > x.vdc) { v[k] = x.vdc; fl[k] = false; }
            else if (vq < ZERO) { v[k] = ZERO; fl[k] = false; }
            else v[k] = vq;
        }
    }
    int nfl = (int)fl[0] + (int)fl[1] + (int)fl[2];
    T di[3] = {ZERO, ZERO, ZERO};
    if (nfl == 0) {
        T vn = (v[0] + v[1] + v[2]) * T(0.33333333333333333);
        for (int k = 0; k < 3; ++k) {
#pragma HLS UNROLL
            di[k] = T(P.kL * T(v[k] - vn - e[k])) - T(P.kLR * i[k]);
        }
    } else if (nfl == 1) {
        int k = fl[0] ? 0 : (fl[1] ? 1 : 2);
        int j = k == 0 ? 1 : 0, l = k == 2 ? 1 : 2;   // conducting legs, j < l
        T vn = (v[j] + v[l] - e[j] - e[l]) * T(0.5);
        T d0 = T(P.kL * T(v[j] - vn - e[j])) - T(P.kLR * i[j]);
        di[j] = d0; di[l] = -d0; di[k] = ZERO;
    }
    // DC current drawn by legs tied to DC+
    T idc = ZERO;
    for (int k = 0; k < 3; ++k) {
#pragma HLS UNROLL
        if (!fl[k] && v[k] == x.vdc) idc += i[k];
    }
    T n[3];
    for (int k = 0; k < 3; ++k) {
#pragma HLS UNROLL
        n[k] = i[k] + di[k];
    }
    // diode turn-off: a conducting OFF leg whose current changed sign stops at zero
    bool z[3] = {false, false, false};
    for (int k = 0; k < 3; ++k) {
#pragma HLS UNROLL
        if (code[k] == 2 && !fl[k] && ((i[k] > ZERO && n[k] < ZERO) || (i[k] < ZERO && n[k] > ZERO))) z[k] = true;
        if (fl[k]) z[k] = true;
    }
    int nz = (int)z[0] + (int)z[1] + (int)z[2];
    if (nz >= 2) { n[0] = ZERO; n[1] = ZERO; n[2] = ZERO; }
    else if (nz == 1) {
        int k = z[0] ? 0 : (z[1] ? 1 : 2);
        int j = k == 0 ? 1 : 0, l = k == 2 ? 1 : 2;
        T d = (n[j] - n[l]) * T(0.5); n[j] = d; n[l] = -d; n[k] = ZERO;
    }
    x.ia = n[0]; x.ib = n[1]; x.ic = n[2];
    x.vdc = x.vdc - T(P.kC * idc);
    x.c = A.c; x.s = A.s;
    // id = i_alpha*c + i_beta*s ; i_alpha = ia, i_beta = (ib - ic)/sqrt(3)
    T ibeta = T((x.ib - x.ic) * TC(0.57735026918962576451));
    T id = T(x.ia * x.c + ibeta * x.s);
    pk = tmax<T>(pk, T(-id));
}

// 9-state form (phase A top stuck ON)
template <class T, class TC, class TK>
inline void subStepA(const EngParams<T, TC, TK>& P, EngState<T, TC>& x, int lb, int lc, T& pk,
                     const AngleStep<T, TC>& A) {
#pragma HLS INLINE
    subStepA3(P, x, 0, lb, lc, pk, A);
}

// One Euler sub-step for leg state st of fault P.fault: software reference form.
template <class T, class TC, class TK>
inline void subStep(const EngParams<T, TC, TK>& P, EngState<T, TC>& x, int st, T& pk) {
#pragma HLS INLINE
    AngleStep<T, TC> A = angleStep(P, x.c, x.s);
    int la, lb, lc;
    legsOf(P.fault, st, la, lb, lc);
    subStepA3(P, x, la, lb, lc, pk, A);
}

// Terminal cost with the candidate-independent products Ich*c, Ich*s given (full precision).
template <class T, class TC, class TK, class TP>
inline T terminalCostP(const EngParams<T, TC, TK>& P, const EngState<T, TC>& x, T pk, TP ic_c, TP ic_s) {
#pragma HLS INLINE
    T ibeta = T((x.ib - x.ic) * TC(0.57735026918962576451));
    T pa = T(x.ia + ic_c);
    T pb = T(ibeta + ic_s);
    T mag = VOLTE_SQRT(pa, pb);
    return tmax<T>(pk, T(P.Ich + mag));
}

template <class T, class TC, class TK>
inline T terminalCost(const EngParams<T, TC, TK>& P, const EngState<T, TC>& x, T pk) {
#pragma HLS INLINE
    return terminalCostP(P, x, pk, P.Ich * x.c, P.Ich * x.s);
}

// Full decision (software reference). NSUB sub-steps per period.
template <class T, int NSUB, class TC = T, class TK = T>
inline int decide(const EngParams<T, TC, TK>& P, EngState<T, TC> x, int applied, T* jbest = nullptr) {
    T pk0 = T(0);
    for (int k = 0; k < NSUB; ++k) subStep(P, x, applied, pk0);   // compute-delay compensation
    T ib0 = T((x.ib - x.ic) * TC(0.57735026918962576451));
    T start = T(-(x.ia * x.c + ib0 * x.s));
    T best = T(0), j0 = T(0); int bst = -1;
    for (int st = 0; st < numStates(P.fault); ++st) {
        EngState<T, TC> y = x; T pk = start; bool bad = false;
        for (int k = 0; k < NSUB; ++k) { subStep(P, y, st, pk); if (y.vdc > P.vlim) bad = true; }
        T j = terminalCost(P, y, pk);
        if (st == 0) j0 = j;
        if (!bad && (bst < 0 || j < best)) { best = j; bst = st; }
    }
    if (bst < 0) { bst = 0; best = j0; }
    if (bst != 0 && !(best < j0 - shortMargin(P, j0))) bst = 0;
    if (jbest) *jbest = best;
    return bst;
}

} // namespace volte_hw
