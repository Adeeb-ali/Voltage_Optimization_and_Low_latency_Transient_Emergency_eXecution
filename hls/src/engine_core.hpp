// VOLTE engine core - shared by the C++ study (T = double) and HLS (T = ap_fixed).
//
// Closed-loop flux-steering shutdown engine. Every decision period Ts it:
//   1. predicts the measured state to the end of the current period (compute delay),
//   2. predicts each of the 9 legal leg states of B/C for one period,
//   3. scores each by the peak demagnetising current it implies if the motor were
//      shorted afterwards: J = max(peak -id during the period, Ich + |psi/L|)
//      (after an upper ASC the stator flux rotates on a circle),
//   4. rejects states that push the DC link above vlim, and applies the best one
//      (staying in the short unless the gain beats a small hysteresis).
//
// Model: non-salient PMSM in phase variables, Euler steps, isolated neutral,
// closed-form diode / floating-phase logic. Phase A top switch is stuck ON.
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
};

template <class T, class TC = T>
struct EngState {
    T ia, ib, ic;  // phase currents (A), sum = 0
    TC c, s;       // cos/sin of electrical angle
    T vdc;         // DC-link voltage
};

// leg code of healthy legs for state st (0..8): B = st/3, C = st%3; 0 top, 1 bottom, 2 off
inline int legB(int st) { return st / 3; }
inline int legC(int st) { return st % 3; }

template <class T>
inline T tmin(T a, T b) { return a < b ? a : b; }
template <class T>
inline T tmax(T a, T b) { return a > b ? a : b; }

// Candidate-independent part of one sub-step: the rotor angle and the back-emf do not
// depend on the switch state, so hardware computes them once and shares them by all
// 9 candidates (and the compute-delay prediction). e = back-emf at the start of the
// sub-step, (c, s) = angle at its end.
template <class T, class TC>
struct AngleStep { T e[3]; TC c, s; };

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
    return a;
}

// One Euler sub-step with the angle part given. lb / lc = leg codes of B / C
// (0 top, 1 bottom, 2 off). pk tracks max(-id).
template <class T, class TC, class TK>
inline void subStepA(const EngParams<T, TC, TK>& P, EngState<T, TC>& x, int lb, int lc, T& pk,
                     const AngleStep<T, TC>& A) {
#pragma HLS INLINE
    const T ZERO = T(0);
    const T ea = A.e[0], eb = A.e[1], ec = A.e[2];
    T i[3] = {x.ia, x.ib, x.ic};
    T e[3] = {ea, eb, ec};
    int code[3] = {0, lb, lc};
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
    // both healthy legs floating (A is always clamped): open circuit, currents zero
    if (fl[1] && fl[2]) {
        T vn = x.vdc - ea;
        T vbq = vn + eb, vcq = vn + ec;
        bool cb = (vbq > x.vdc) || (vbq < ZERO);
        bool cc = (vcq > x.vdc) || (vcq < ZERO);
        if (cb) { v[1] = vbq > x.vdc ? x.vdc : ZERO; fl[1] = false; }
        if (cc) { v[2] = vcq > x.vdc ? x.vdc : ZERO; fl[2] = false; }
        if (!cb && !cc) { v[1] = vbq; v[2] = vcq; }
    }
    // exactly one floating leg k: required voltage (v_j+v_l)/2 + 1.5 e_k
    for (int k = 1; k < 3; ++k) {
#pragma HLS UNROLL
        int j = (k == 1) ? 0 : 0, l = (k == 1) ? 2 : 1;
        bool only = fl[k] && !fl[3 - k];
        if (only) {
            T vq = (v[j] + v[l]) * T(0.5) + e[k] * T(1.5);
            if (vq > x.vdc) { v[k] = x.vdc; fl[k] = false; }
            else if (vq < ZERO) { v[k] = ZERO; fl[k] = false; }
            else v[k] = vq;
        }
    }
    int nfl = (int)fl[1] + (int)fl[2];
    T di[3] = {ZERO, ZERO, ZERO};
    if (nfl == 0) {
        T vn = (v[0] + v[1] + v[2]) * T(0.33333333333333333);
        for (int k = 0; k < 3; ++k) {
#pragma HLS UNROLL
            di[k] = T(P.kL * T(v[k] - vn - e[k])) - T(P.kLR * i[k]);
        }
    } else if (nfl == 1) {
        int k = fl[1] ? 1 : 2, l = fl[1] ? 2 : 1;   // j = 0 (phase A)
        T vn = (v[0] + v[l] - e[0] - e[l]) * T(0.5);
        T d0 = T(P.kL * T(v[0] - vn - e[0])) - T(P.kLR * i[0]);
        di[0] = d0; di[l] = -d0; di[k] = ZERO;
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
    for (int k = 1; k < 3; ++k) {
#pragma HLS UNROLL
        if (code[k] == 2 && !fl[k] && ((i[k] > ZERO && n[k] < ZERO) || (i[k] < ZERO && n[k] > ZERO))) z[k] = true;
        if (fl[k]) z[k] = true;
    }
    if (z[1] && z[2]) { n[0] = ZERO; n[1] = ZERO; n[2] = ZERO; }
    else if (z[1]) { T d = (n[0] - n[2]) * T(0.5); n[0] = d; n[2] = -d; n[1] = ZERO; }
    else if (z[2]) { T d = (n[0] - n[1]) * T(0.5); n[0] = d; n[1] = -d; n[2] = ZERO; }
    x.ia = n[0]; x.ib = n[1]; x.ic = n[2];
    x.vdc = x.vdc - T(P.kC * idc);
    x.c = A.c; x.s = A.s;
    // id = i_alpha*c + i_beta*s ; i_alpha = ia, i_beta = (ib - ic)/sqrt(3)
    T ibeta = T((x.ib - x.ic) * TC(0.57735026918962576451));
    T id = T(x.ia * x.c + ibeta * x.s);
    pk = tmax<T>(pk, T(-id));
}

// One Euler sub-step for leg state st (0..8): software reference form.
template <class T, class TC, class TK>
inline void subStep(const EngParams<T, TC, TK>& P, EngState<T, TC>& x, int st, T& pk) {
#pragma HLS INLINE
    AngleStep<T, TC> A = angleStep(P, x.c, x.s);
    subStepA(P, x, legB(st), legC(st), pk, A);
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
    for (int st = 0; st < 9; ++st) {
        EngState<T, TC> y = x; T pk = start; bool bad = false;
        for (int k = 0; k < NSUB; ++k) { subStep(P, y, st, pk); if (y.vdc > P.vlim) bad = true; }
        T j = terminalCost(P, y, pk);
        if (st == 0) j0 = j;
        if (!bad && (bst < 0 || j < best)) { best = j; bst = st; }
    }
    if (bst < 0) { bst = 0; best = j0; }
    if (bst != 0 && !(best < j0 - P.hyst)) bst = 0;
    if (jbest) *jbest = best;
    return bst;
}

} // namespace volte_hw
