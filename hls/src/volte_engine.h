// VOLTE shutdown engine - HLS top-level types and interface.
#pragma once
#include <ap_fixed.h>
#include <ap_int.h>
#include <hls_math.h>
#include <hls_stream.h>
#include <cmath>

typedef ap_fixed<25, 13> val_t;    // A / V : range +-4096, LSB 2^-12
typedef ap_fixed<18, 2>  coef_t;   // cos / sin : range +-2, LSB 2^-16
typedef ap_ufixed<18, -4> gain_t;  // h/L, hR/L, h/C : range [0, 1/16), LSB 2^-22
typedef ap_ufixed<50, 26> sq_t;    // squared magnitude, exact for val_t inputs (24 fraction bits)

// |(a, b)| rounded down to the val_t LSB. Digit-by-digit integer square root of the exact
// a^2 + b^2: with 24 fraction bits in, the 25-bit root has the 12 fraction bits of val_t.
// Plain compare-subtract steps, so several steps fit in one clock (shorter than hls::sqrt).
inline val_t volte_mag(val_t a, val_t b) {
#pragma HLS INLINE
    sq_t m2 = sq_t(a * a) + sq_t(b * b);
    ap_uint<50> n = m2.range(49, 0);
    ap_uint<25> root = 0;
    ap_uint<28> rem = 0;
ISQRT:
    for (int i = 24; i >= 0; --i) {
#pragma HLS UNROLL
        rem = (rem << 2) | (ap_uint<28>)n.range(2 * i + 1, 2 * i);
        ap_uint<28> trial = ((ap_uint<28>)root << 2) | 1;
        if (rem >= trial) { rem -= trial; root = (root << 1) | 1; }
        else root = root << 1;
    }
    val_t r;
    if (root[24]) r = val_t(4095.999755859375);   // beyond the val_t range: saturate
    else r.range(24, 0) = root;
    return r;
}
inline double volte_mag(double a, double b) { return std::sqrt(a * a + b * b); }
#define VOLTE_SQRT(a, b) volte_mag(a, b)

#include "engine_core.hpp"

constexpr int VOLTE_NSUB = 2;   // Euler sub-steps per 1 us decision period

void volte_engine(
    // measured state at the start of the period
    val_t ia, val_t ib, val_t ic, coef_t c, coef_t s, val_t vdc, ap_uint<5> applied,
    // motor values (written by the ARM, updated online)
    gain_t kL, gain_t kLR, val_t Ich, val_t ewl, gain_t kC, coef_t cr, coef_t sr,
    val_t vlim, val_t hyst,
    ap_uint<1> fault,   // 0 top switch stuck ON (9 states), 1 stuck OFF (18 states)
    ap_uint<4> relsh,   // margin toward the short = J(short) / 2^relsh (0 = hysteresis only)
    // decision
    ap_uint<5>* next_state, val_t* jbest);
