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

inline void engine_decide(const volte_hw::EngParams<val_t, coef_t, gain_t>& P,
                          volte_hw::EngState<val_t, coef_t> x, leg_state_t applied,
                          leg_state_t* next_state, val_t* jbest) {
#pragma HLS INLINE
    using namespace volte_hw;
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
    const ap_uint<1> f = P.fault;
    const int nst = f ? 18 : 9;
    // 1. compute-delay compensation: predict to the end of the current period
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
    // 2. predict the legal leg states (one shared pipelined datapath, II=1); the choice
    //    (DC-link limit, lowest predicted peak) is tracked as the candidates leave the pipeline
    int bst = 0; val_t best = 0, j0 = 0;
    bool any = false;
CAND:
    for (int st = 0; st < nst; ++st) {
#pragma HLS PIPELINE II=1
#pragma HLS LOOP_TRIPCOUNT min=9 max=18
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
        if (st == 0) j0 = j;
        if (!b && (!any || j < best)) { best = j; bst = st; any = true; }
    }
    // 3. no safe candidate: short; otherwise leave the short only by the margin
    if (!any) { bst = 0; best = j0; }
    if (bst != 0 && !(best < j0 - shortMargin(P, j0))) { bst = 0; }
    *next_state = bst;
    *jbest = best;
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
