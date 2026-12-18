// VOLTE virtual motor core - trig-free port of model/motor.hpp (detailed reference)
// for the FPGA test bench. Templated on T (float in hardware, double for checking).
// Same physics: saliency, q-axis saturation, 5th-harmonic flux, diode drops,
// floating-phase logic, unbalanced phase-C resistance, DC link with battery open.
#pragma once

namespace volte_vm {

template <class T>
struct VmParams {
    T psi1, psi5, Ld, Lq, R, satK, invSatI2, Rimb, C, vdrop, w;
    T cw, sw;   // cos/sin(w*dt)
    T dt;
};

template <class T>
struct VmState { T id, iq, c, s, vdc; };   // c,s = cos/sin(theta)

template <class T> inline T vabs(T a) { return a < T(0) ? T(-a) : a; }
template <class T> inline T vmax(T a, T b) { return a > b ? a : b; }

// cos/sin of (theta - k*120deg)
template <class T>
inline void phaseCS(T c, T s, int k, T& ca, T& sa) {
    const T h = T(0.5), r = T(0.86602540378443864676);
    if (k == 0) { ca = c; sa = s; }
    else if (k == 1) { ca = -h * c + r * s; sa = -h * s - r * c; }
    else { ca = -h * c - r * s; sa = -h * s + r * c; }
}

template <class T>
struct Harm { T c5, s5, c6, s6; };

template <class T>
inline Harm<T> harmonics(T c, T s) {
#pragma HLS INLINE off
#pragma HLS ALLOCATION operation instances=fmul limit=1
#pragma HLS ALLOCATION operation instances=fadd limit=1
#pragma HLS ALLOCATION operation instances=fsub limit=1
#pragma HLS ALLOCATION operation instances=fdiv limit=1
    T c2 = c * c - s * s, s2 = T(2) * c * s;
    T c4 = c2 * c2 - s2 * s2, s4 = T(2) * c2 * s2;
    Harm<T> h;
    h.c5 = c4 * c - s4 * s; h.s5 = s4 * c + c4 * s;
    h.c6 = c4 * c2 - s4 * s2; h.s6 = s4 * c2 + c4 * s2;
    return h;
}

template <class T>
inline void toAbc(const VmState<T>& x, T* i) {
#pragma HLS INLINE off
#pragma HLS ALLOCATION operation instances=fmul limit=1
#pragma HLS ALLOCATION operation instances=fadd limit=1
#pragma HLS ALLOCATION operation instances=fsub limit=1
#pragma HLS ALLOCATION operation instances=fdiv limit=1
    for (int k = 0; k < 3; ++k) {
        T ca, sa; phaseCS(x.c, x.s, k, ca, sa);
        i[k] = x.id * ca - x.iq * sa;
    }
}

template <class T>
inline void deriv(const VmParams<T>& m, const VmState<T>& x, const T* v, const T* ia, T& did, T& diq) {
#pragma HLS INLINE off
#pragma HLS ALLOCATION operation instances=fmul limit=1
#pragma HLS ALLOCATION operation instances=fadd limit=1
#pragma HLS ALLOCATION operation instances=fsub limit=1
#pragma HLS ALLOCATION operation instances=fdiv limit=1
    T v2 = v[2] - m.Rimb * ia[2];
    T al = T(2.0 / 3.0) * (v[0] - T(0.5) * v[1] - T(0.5) * v2);
    T be = T(0.57735026918962576451) * (v[1] - v2);
    T vd = al * x.c + be * x.s;
    T vq = -al * x.s + be * x.c;
    T r = x.iq * x.iq * m.invSatI2; if (r > T(1)) r = T(1);
    T Lq = m.Lq * (T(1) - m.satK * r);
    Harm<T> h = harmonics(x.c, x.s);
    T psid = m.psi1 + m.psi5 * h.c6, psiq = m.psi5 * h.s6;
    T dpsid = -T(6) * m.w * m.psi5 * h.s6, dpsiq = T(6) * m.w * m.psi5 * h.c6;
    did = (vd - m.R * x.id + m.w * (Lq * x.iq + psiq) - dpsid) / m.Ld;
    diq = (vq - m.R * x.iq - m.w * (m.Ld * x.id + psid) - dpsiq) / Lq;
}

template <class T>
inline T dik(const VmParams<T>& m, const VmState<T>& x, T did, T diq, int k) {
#pragma HLS INLINE off
#pragma HLS ALLOCATION operation instances=fmul limit=1
#pragma HLS ALLOCATION operation instances=fadd limit=1
#pragma HLS ALLOCATION operation instances=fsub limit=1
#pragma HLS ALLOCATION operation instances=fdiv limit=1
    T ca, sa; phaseCS(x.c, x.s, k, ca, sa);
    return did * ca - diq * sa - m.w * (x.id * sa + x.iq * ca);
}

// leg codes: 0 top, 1 bottom, 2 off
template <class T>
inline void resolve(const VmParams<T>& m, const VmState<T>& x, const int* g, const T* ia, T* v, bool* fl) {
#pragma HLS INLINE off
#pragma HLS ALLOCATION operation instances=fmul limit=1
#pragma HLS ALLOCATION operation instances=fadd limit=1
#pragma HLS ALLOCATION operation instances=fsub limit=1
#pragma HLS ALLOCATION operation instances=fdiv limit=1
    const T eps = T(1e-6);
    for (int k = 0; k < 3; ++k) {
        fl[k] = false;
        if (g[k] == 0) v[k] = x.vdc - (ia[k] > T(0) ? m.vdrop : -m.vdrop);
        else if (g[k] == 1) v[k] = (ia[k] > T(0) ? -m.vdrop : m.vdrop);
        else if (ia[k] > eps) v[k] = -m.vdrop;
        else if (ia[k] < -eps) v[k] = x.vdc + m.vdrop;
        else { v[k] = T(0); fl[k] = true; }
    }
    for (int it = 0; it < 4; ++it) {
        int nf = (int)fl[0] + (int)fl[1] + (int)fl[2];
        if (nf == 0) return;
        bool changed = false;
        if (nf == 1) {
            int k = fl[0] ? 0 : (fl[1] ? 1 : 2);
            T d0, q0, d1, q1;
            v[k] = T(0); deriv(m, x, v, ia, d0, q0); T f0 = dik(m, x, d0, q0, k);
            v[k] = T(1); deriv(m, x, v, ia, d1, q1); T f1 = dik(m, x, d1, q1, k);
            T vk = -f0 / (f1 - f0);
            if (vk > x.vdc + m.vdrop) { v[k] = x.vdc + m.vdrop; fl[k] = false; changed = true; }
            else if (vk < -m.vdrop) { v[k] = -m.vdrop; fl[k] = false; changed = true; }
            else v[k] = vk;
        } else {
            Harm<T> h = harmonics(x.c, x.s);
            T e[3];
            for (int k = 0; k < 3; ++k) {
                T ca, sa; phaseCS(x.c, x.s, k, ca, sa);
                // sin(5a) with a = theta - k*120 => sin(5 theta - k*600) = sin(5 theta + k*120)
                T c5a, s5a; phaseCS(h.c5, h.s5, (3 - k) % 3, c5a, s5a);
                e[k] = -m.w * m.psi1 * sa - T(5) * m.w * m.psi5 * s5a;
            }
            if (nf == 2) {
                int j = !fl[0] ? 0 : (!fl[1] ? 1 : 2);
                T vn = v[j] - e[j];
                for (int k = 0; k < 3; ++k) if (fl[k]) {
                    T vk = vn + e[k];
                    if (vk > x.vdc) { v[k] = x.vdc + m.vdrop; fl[k] = false; changed = true; }
                    else if (vk < T(0)) { v[k] = -m.vdrop; fl[k] = false; changed = true; }
                    else v[k] = vk;
                }
                if (changed) return;
            } else {
                int kmax = 0, kmin = 0;
                for (int k = 1; k < 3; ++k) { if (e[k] > e[kmax]) kmax = k; if (e[k] < e[kmin]) kmin = k; }
                if (e[kmax] - e[kmin] > x.vdc) {
                    v[kmax] = x.vdc + m.vdrop; v[kmin] = -m.vdrop;
                    fl[kmax] = fl[kmin] = false; changed = true;
                } else {
                    for (int k = 0; k < 3; ++k) v[k] = T(0.5) * x.vdc + e[k];
                    return;
                }
            }
        }
        if (!changed) return;
    }
}

template <class T>
inline void rotate(const VmParams<T>& m, T& c, T& s) {
    T c2 = c * m.cw - s * m.sw, s2 = s * m.cw + c * m.sw;
    T n = T(1.5) - T(0.5) * (c2 * c2 + s2 * s2);   // renormalise
    c = c2 * n; s = s2 * n;
}

template <class T>
inline void step(const VmParams<T>& m, VmState<T>& x, const int* g) {
#pragma HLS INLINE off
#pragma HLS ALLOCATION operation instances=fmul limit=1
#pragma HLS ALLOCATION operation instances=fadd limit=1
#pragma HLS ALLOCATION operation instances=fsub limit=1
#pragma HLS ALLOCATION operation instances=fdiv limit=1
    T ia[3]; toAbc(x, ia);
    T v[3]; bool fl[3];
    resolve(m, x, g, ia, v, fl);
    T half = T(0.5) * x.vdc;
    T d1, q1; deriv(m, x, v, ia, d1, q1);
    T idc1 = T(0);
    for (int k = 0; k < 3; ++k) if (!fl[k] && v[k] > half) idc1 += ia[k];
    VmState<T> y = x;
    y.id += m.dt * d1; y.iq += m.dt * q1; rotate(m, y.c, y.s); y.vdc -= m.dt * idc1 / m.C;
    T ib[3]; toAbc(y, ib);
    T d2, q2; deriv(m, y, v, ib, d2, q2);
    T idc2 = T(0);
    for (int k = 0; k < 3; ++k) if (!fl[k] && v[k] > half) idc2 += ib[k];
    x.id += T(0.5) * m.dt * (d1 + d2);
    x.iq += T(0.5) * m.dt * (q1 + q2);
    x.c = y.c; x.s = y.s;
    x.vdc -= T(0.5) * m.dt * (idc1 + idc2) / m.C;
    T ic[3]; toAbc(x, ic);
    int nz = 0, zk0 = 0;
    for (int k = 0; k < 3; ++k) {
        bool off = (g[k] == 2);
        bool z = (off && !fl[k] && (ia[k] * ic[k] < T(0) || vabs(ic[k]) < T(1e-6))) || (off && fl[k]);
        if (z) { if (nz == 0) zk0 = k; ++nz; }
    }
    if (nz >= 2) { x.id = T(0); x.iq = T(0); }
    else if (nz == 1) {
        int k = zk0, o1 = (k + 1) % 3, o2 = (k + 2) % 3;
        T d = T(0.5) * (ic[o1] - ic[o2]);
        T i2[3]; i2[k] = T(0); i2[o1] = d; i2[o2] = -d;
        T al = T(2.0 / 3.0) * (i2[0] - T(0.5) * i2[1] - T(0.5) * i2[2]);
        T be = T(0.57735026918962576451) * (i2[1] - i2[2]);
        x.id = al * x.c + be * x.s;
        x.iq = -al * x.s + be * x.c;
    }
}

} // namespace volte_vm
