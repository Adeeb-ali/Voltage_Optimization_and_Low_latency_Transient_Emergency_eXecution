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
typedef ap_ufixed<44, 24> sq_t;    // squared magnitude

inline val_t volte_mag(val_t a, val_t b) {
#pragma HLS INLINE
    sq_t m2 = sq_t(a * a) + sq_t(b * b);
    return val_t(hls::sqrt(m2));
}
inline double volte_mag(double a, double b) { return std::sqrt(a * a + b * b); }
#define VOLTE_SQRT(a, b) volte_mag(a, b)

#include "engine_core.hpp"

constexpr int VOLTE_NSUB = 2;   // Euler sub-steps per 1 us decision period

void volte_engine(
    // measured state at the start of the period
    val_t ia, val_t ib, val_t ic, coef_t c, coef_t s, val_t vdc, ap_uint<4> applied,
    // motor values (written by the ARM, updated online)
    gain_t kL, gain_t kLR, val_t Ich, val_t ewl, gain_t kC, coef_t cr, coef_t sr,
    val_t vlim, val_t hyst,
    // decision
    ap_uint<4>* next_state, val_t* jbest);
