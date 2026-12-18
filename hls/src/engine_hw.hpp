// VOLTE engine - hardware decision function shared by both engine tops.
#pragma once
#include "volte_engine.h"

// state packet (160 bits): ia[24:0] ib[49:25] ic[74:50] c[92:75] s[110:93] vdc[135:111] applied[139:136]
typedef ap_uint<160> st_pkt_t;
// decision packet (32 bits): next_state[3:0] jbest[28:4]
typedef ap_uint<32> dec_pkt_t;

inline void engine_decide(const volte_hw::EngParams<val_t, coef_t, gain_t>& P,
                          volte_hw::EngState<val_t, coef_t> x, ap_uint<4> applied,
                          ap_uint<4>* next_state, val_t* jbest) {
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
    // leg codes of B / C for a 4-bit state (no divider in hardware)
    static const ap_uint<2> LB[16] = {0, 0, 0, 1, 1, 1, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2};   // 9..15: off, as st/3 >= 3 was
    static const ap_uint<2> LC[16] = {0, 1, 2, 0, 1, 2, 0, 1, 2, 0, 1, 2, 0, 1, 2, 0};
    // 1. compute-delay compensation: predict to the end of the current period
    val_t pk0 = 0;
    const int ab = LB[applied], ac = LC[applied];
DELAY:
    for (int k = 0; k < VOLTE_NSUB; ++k) {
#pragma HLS UNROLL
        subStepA(P, x, ab, ac, pk0, A[k]);
    }
    val_t ib0 = val_t((x.ib - x.ic) * coef_t(0.57735026918962576451));
    val_t start = val_t(-(x.ia * x.c + ib0 * x.s));
    // 2. predict the 9 legal leg states (one shared pipelined datapath, II=1)
    val_t J[9];
    bool bad[9];
#pragma HLS ARRAY_PARTITION variable=J complete
#pragma HLS ARRAY_PARTITION variable=bad complete
    ap_uint<2> lb = 0, lc = 0;
CAND:
    for (int st = 0; st < 9; ++st) {
#pragma HLS PIPELINE II=1
        EngState<val_t, coef_t> y = x;
        val_t pk = start;
        bool b = false;
        for (int k = 0; k < VOLTE_NSUB; ++k) {
#pragma HLS UNROLL
            subStepA(P, y, (int)lb, (int)lc, pk, A[VOLTE_NSUB + k]);
            if (y.vdc > P.vlim) b = true;
        }
        J[st] = terminalCostP(P, y, pk, ichc, ichs);
        bad[st] = b;
        if (lc == 2) { lc = 0; ++lb; } else ++lc;
    }
    // 3. choose: DC-link limit, lowest predicted peak, hysteresis toward the short
    int bst = 0; val_t best = J[0];
    bool any = !bad[0];
SEL:
    for (int st = 1; st < 9; ++st) {
#pragma HLS UNROLL
        if (!bad[st] && (!any || J[st] < best)) { best = J[st]; bst = st; any = true; }
    }
    if (!any) { bst = 0; best = J[0]; }
    if (bst != 0 && !(best < J[0] - P.hyst)) { bst = 0; }
    *next_state = bst;
    *jbest = best;
}

inline st_pkt_t pack_state(val_t ia, val_t ib, val_t ic, coef_t c, coef_t s, val_t vdc, ap_uint<4> applied) {
#pragma HLS INLINE
    st_pkt_t p = 0;
    p.range(24, 0) = ia.range(24, 0);
    p.range(49, 25) = ib.range(24, 0);
    p.range(74, 50) = ic.range(24, 0);
    p.range(92, 75) = c.range(17, 0);
    p.range(110, 93) = s.range(17, 0);
    p.range(135, 111) = vdc.range(24, 0);
    p.range(139, 136) = applied;
    return p;
}

inline void unpack_state(st_pkt_t p, volte_hw::EngState<val_t, coef_t>& x, ap_uint<4>& applied) {
#pragma HLS INLINE
    x.ia.range(24, 0) = p.range(24, 0);
    x.ib.range(24, 0) = p.range(49, 25);
    x.ic.range(24, 0) = p.range(74, 50);
    x.c.range(17, 0) = p.range(92, 75);
    x.s.range(17, 0) = p.range(110, 93);
    x.vdc.range(24, 0) = p.range(135, 111);
    applied = p.range(139, 136);
}
