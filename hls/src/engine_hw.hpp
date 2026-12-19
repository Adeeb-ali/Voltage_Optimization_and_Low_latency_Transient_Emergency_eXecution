// VOLTE engine - hardware decision function shared by both engine tops.
#pragma once
#include "volte_engine.h"

// state packet (160 bits): ia[24:0] ib[49:25] ic[74:50] c[92:75] s[110:93] vdc[135:111] applied[140:136]
typedef ap_uint<160> st_pkt_t;
// decision packet (32 bits): next_state[4:0] jbest[29:5]
typedef ap_uint<32> dec_pkt_t;
typedef ap_uint<5> leg_state_t;

// leg codes of A / B / C indexed by (fault, state) = 32 * fault + state; same mapping as
// volte_hw::legsOf (checked in the C testbench). Unused states: all legs off.
static const ap_uint<2> LEG_A[64] = {0, 0, 0, 0, 0, 0, 0, 0, 0, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 1, 1, 1, 1, 1, 1, 1, 1, 1, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2};
static const ap_uint<2> LEG_B[64] = {0, 0, 0, 1, 1, 1, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 1, 1, 1, 0, 0, 0, 2, 2, 2, 1, 1, 1, 0, 0, 0, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2};
static const ap_uint<2> LEG_C[64] = {0, 1, 2, 0, 1, 2, 0, 1, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 1, 0, 2, 1, 0, 2, 1, 0, 2, 1, 0, 2, 1, 0, 2, 1, 0, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2};

// Robust mode (stuck ON, nmod > 1): only the clamped-leg states are candidates; the extra
// models follow from the nominal prediction in the same pipeline slot (engine_core.hpp).
static const ap_uint<4> CL_ST[4] = {0, 1, 3, 4};

typedef volte_hw::RobustParams<val_t, coef_t, gain_t> rob_t;


inline void engine_decide(const volte_hw::EngParams<val_t, coef_t, gain_t>& P, const rob_t& R,
                          volte_hw::EngState<val_t, coef_t> x, leg_state_t applied,
                          leg_state_t* next_state, val_t* jbest) {
#pragma HLS INLINE
    using namespace volte_hw;
    const ap_uint<1> f = P.fault;
    const int nmod = f ? 1 : (R.nmod < 1 ? 1 : (R.nmod > 3 ? 3 : (int)R.nmod));
    const bool rob = nmod > 1;
    // 0. candidate-independent angle / back-emf chain for all 2*NSUB sub-steps
    //    (computed once instead of once per candidate; bit-identical to the per-candidate form)
    AngleStep<val_t, coef_t> A[2 * VOLTE_NSUB];
#pragma HLS ARRAY_PARTITION variable=A complete
    A[0] = angleStep(P, x.c, x.s);
ANG:
    for (int k = 1; k < 2 * VOLTE_NSUB; ++k) {
#pragma HLS UNROLL
        A[k] = angleStep(P, A[k - 1].c, A[k - 1].s);
    }
    const coef_t cT = A[2 * VOLTE_NSUB - 1].c, sT = A[2 * VOLTE_NSUB - 1].s;
    const auto ichc = P.Ich * cT;   // full-precision products, as in terminalCost
    const auto ichs = P.Ich * sT;
    // 1. compute-delay compensation: predict to the end of the current period
    const EngState<val_t, coef_t> x0 = x;
    val_t pk0 = 0;
    const ap_uint<6> ai = (f, applied);
    const int aa = LEG_A[ai], ab = LEG_B[ai], ac = LEG_C[ai];
DELAY:
    for (int k = 0; k < VOLTE_NSUB; ++k) {
#pragma HLS UNROLL
        subStepA3(P, x, aa, ab, ac, pk0, A[k]);
    }
    val_t ib0 = val_t((x.ib - x.ic) * coef_t(0.57735026918962576451));
    val_t start = val_t(-(x.ia * x.c + ib0 * x.s));
    // models 1 and 2. With all legs clamped the scaled steps collapse to
    //   model 1: y1 = (1 - aL) x0 + aL y        model 2: y2 = y + C,  C = kd2 * (Sd + Sc)
    // (x0 = measured state, y = nominal prediction at the end of the candidate period). Each model's
    // J = max(start, Ich_m + |i_ab(y_m) + Ich_m e^j thetaT|), so the in-loop work is one multiply
    // level and a square root; the constants below depend only on x0 and the angle chain and are
    // ready before the compute-delay step ends.
    const coef_t K3 = coef_t(0.57735026918962576451);
    const coef_t om = coef_t(coef_t(1) - R.aL);
    const coef_t aK = coef_t(R.aL * K3);
    const val_t b0 = val_t((x0.ib - x0.ic) * K3);
    const val_t Kpa1 = val_t(x0.ia * om + R.Ich1 * cT);
    const val_t Kpb1 = val_t(b0 * om + R.Ich1 * sT);
    const val_t Kv1 = val_t(x0.vdc * om);
    // C in alpha-beta: C_a = kd2 * sum sin(theta_j), C_b = -kd2 * sum cos(theta_j), over the four sub-steps
    const val_t ss = val_t(val_t(x0.s) + val_t(A[0].s) + val_t(A[1].s) + val_t(A[2].s));
    const val_t cs = val_t(val_t(x0.c) + val_t(A[0].c) + val_t(A[1].c) + val_t(A[2].c));
    const val_t Kpa2 = val_t(R.kd2 * ss + R.Ich2 * cT);
    const val_t Kpb2 = val_t(R.Ich2 * sT - R.kd2 * cs);
    EngParams<val_t, coef_t, gain_t> P1 = P, P2 = P;
    P1.Ich = R.Ich1; P2.Ich = R.Ich2;
    // 2. predict the candidates (one shared pipelined datapath, II=1); in robust mode the four
    //    clamped states, each also scored under models 1 and 2
    val_t J0[18], J1[9], J2[9];
    bool bad[18];
#pragma HLS ARRAY_PARTITION variable=J0 complete
#pragma HLS ARRAY_PARTITION variable=J1 complete
#pragma HLS ARRAY_PARTITION variable=J2 complete
#pragma HLS ARRAY_PARTITION variable=bad complete
    for (int q = 0; q < 18; ++q) {
#pragma HLS UNROLL
        bad[q] = rob;   // robust mode: states not visited stay excluded
        J0[q] = 0;
        if (q < 9) { J1[q] = 0; J2[q] = 0; }
    }
    const int ncand = f ? 18 : (rob ? 4 : 9);
    // plain mode: the choice is tracked as candidates leave the pipeline (as in the original engine)
    int bstt = 0; val_t bestt = 0, j0t = 0; bool anyt = false;
CAND:
    for (int i = 0; i < ncand; ++i) {
#pragma HLS PIPELINE II=1
#pragma HLS LOOP_TRIPCOUNT min=4 max=18
        const int st = rob ? (int)CL_ST[i] : i;
        const ap_uint<6> si = (f, ap_uint<5>(st));
        const int la = LEG_A[si], lb = LEG_B[si], lc = LEG_C[si];
        EngState<val_t, coef_t> y = x;
        val_t pk = start;
        bool b = false;
        for (int k = 0; k < VOLTE_NSUB; ++k) {
#pragma HLS UNROLL
            subStepA3(P, y, la, lb, lc, pk, A[VOLTE_NSUB + k]);
            if (y.vdc > P.vlim) b = true;
        }
        const val_t j = terminalCostP(P, y, pk, ichc, ichs);
        J0[st] = j;
        if (st == 0) j0t = j;
        if (!b && (!anyt || j < bestt)) { bestt = j; bstt = st; anyt = true; }
        if (rob) {
            const auto dib = y.ib - y.ic;
            const val_t pa1 = val_t(Kpa1 + y.ia * R.aL), pb1 = val_t(Kpb1 + dib * aK);
            const val_t v1 = val_t(Kv1 + y.vdc * R.aL);
            J1[st] = tmax<val_t>(start, val_t(R.Ich1 + volte_mag18(pa1, pb1)));
            if (v1 > P.vlim) b = true;
            if (nmod > 2) {
                const val_t pa2 = val_t(Kpa2 + y.ia), pb2 = val_t(Kpb2 + dib * K3);
                J2[st] = tmax<val_t>(start, val_t(R.Ich2 + volte_mag18(pa2, pb2)));
            }
        }
        bad[st] = b;
    }
    // 3. choice
    if (!rob) {
        // plain engine: lowest predicted J; leave the short only by the margin
        if (!anyt) { bstt = 0; bestt = j0t; }
        if (bstt != 0 && !(bestt < j0t - shortMargin(P, j0t))) bstt = 0;
        *next_state = bstt;
        *jbest = bestt;
        return;
    }
    // robust: lowest nominal J among the clamped states every model accepts (regret below -margin);
    // only states 0, 1, 3, 4 were visited. Ties keep the lower index.
    val_t margin = shortMargin(P, J0[0]);
    margin = tmax<val_t>(margin, shortMargin(P1, J1[0]));
    if (nmod > 2) margin = tmax<val_t>(margin, shortMargin(P2, J2[0]));
    const val_t nm = val_t(-margin);
    bool ok[4], nb[4];
    val_t v[4];
#pragma HLS ARRAY_PARTITION variable=ok complete
#pragma HLS ARRAY_PARTITION variable=nb complete
#pragma HLS ARRAY_PARTITION variable=v complete
SEL:
    for (int k = 0; k < 4; ++k) {
#pragma HLS UNROLL
        const int q = CL_ST[k];
        nb[k] = !bad[q];
        bool a = nb[k] && k != 0 && val_t(J0[q] - J0[0]) < nm && val_t(J1[q] - J1[0]) < nm;
        if (nmod > 2 && !(val_t(J2[q] - J2[0]) < nm)) a = false;
        ok[k] = a; v[k] = J0[q];
    }
    // pairs (0,1) and (2,3), then the final pair
    const bool tA = ok[0] && (!ok[1] || !(v[1] < v[0])), tB = ok[2] && (!ok[3] || !(v[3] < v[2]));
    const val_t vA = tA ? v[0] : v[1], vB = tB ? v[2] : v[3];
    const int iA = tA ? 0 : 1, iB = tB ? 2 : 3;
    const bool oA = ok[0] || ok[1], oB = ok[2] || ok[3];
    const bool tF = oA && (!oB || !(vB < vA));
    const int bst = (oA || oB) ? (int)CL_ST[tF ? iA : iB] : 0;
    const val_t bj = tF ? vA : vB;
    const bool uA = nb[0] && (!nb[1] || !(v[1] < v[0])), uB = nb[2] && (!nb[3] || !(v[3] < v[2]));
    const val_t wA = uA ? v[0] : v[1], wB = uB ? v[2] : v[3];
    const bool nA = nb[0] || nb[1], nB = nb[2] || nb[3];
    const val_t ball = (nA && (!nB || !(wB < wA))) ? wA : wB;
    const bool any = nA || nB;
    *next_state = bst;
    *jbest = bst ? bj : (any ? ball : J0[0]);
}

inline st_pkt_t pack_state(val_t ia, val_t ib, val_t ic, coef_t c, coef_t s, val_t vdc, leg_state_t applied) {
#pragma HLS INLINE
    st_pkt_t p = 0;
    p.range(24, 0) = ia.range(24, 0);
    p.range(49, 25) = ib.range(24, 0);
    p.range(74, 50) = ic.range(24, 0);
    p.range(92, 75) = c.range(17, 0);
    p.range(110, 93) = s.range(17, 0);
    p.range(135, 111) = vdc.range(24, 0);
    p.range(140, 136) = applied;
    return p;
}

inline void unpack_state(st_pkt_t p, volte_hw::EngState<val_t, coef_t>& x, leg_state_t& applied) {
#pragma HLS INLINE
    x.ia.range(24, 0) = p.range(24, 0);
    x.ib.range(24, 0) = p.range(49, 25);
    x.ic.range(24, 0) = p.range(74, 50);
    x.c.range(17, 0) = p.range(92, 75);
    x.s.range(17, 0) = p.range(110, 93);
    x.vdc.range(24, 0) = p.range(135, 111);
    applied = p.range(140, 136);
}

inline dec_pkt_t pack_decision(leg_state_t st, val_t jbest) {
#pragma HLS INLINE
    dec_pkt_t d = 0;
    d.range(4, 0) = st;
    d.range(29, 5) = jbest.range(24, 0);
    return d;
}
