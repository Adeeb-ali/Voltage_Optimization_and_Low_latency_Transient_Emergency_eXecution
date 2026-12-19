// VOLTE shutdown engine - one closed-loop decision per call (every 1 us).
#include "engine_hw.hpp"
using namespace volte_hw;

void volte_engine(val_t ia, val_t ib, val_t ic, coef_t c, coef_t s, val_t vdc, leg_state_t applied,
                  gain_t kL, gain_t kLR, val_t Ich, val_t ewl, gain_t kC, coef_t cr, coef_t sr,
                  val_t vlim, val_t hyst, ap_uint<1> fault, ap_uint<4> relsh,
                  ap_uint<2> nmod, val_t Ich1, coef_t aL, val_t Ich2, val_t kd2,
                  leg_state_t* next_state, val_t* jbest) {
#pragma HLS INTERFACE mode=s_axilite port=ia bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=ib bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=ic bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=c bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=s bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=vdc bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=applied bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=kL bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=kLR bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=Ich bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=ewl bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=kC bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=cr bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=sr bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=vlim bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=hyst bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=fault bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=relsh bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=nmod bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=Ich1 bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=aL bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=Ich2 bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=kd2 bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=next_state bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=jbest bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=return bundle=ctrl

    EngParams<val_t, coef_t, gain_t> P;
    P.kL = kL; P.kLR = kLR; P.Ich = Ich; P.ewl = ewl; P.kC = kC; P.cr = cr; P.sr = sr;
    P.vlim = vlim; P.hyst = hyst; P.eps = val_t(0.5); P.fault = fault; P.relShift = relsh;

    EngState<val_t, coef_t> x;
    x.ia = ia; x.ib = ib; x.ic = ic; x.c = c; x.s = s; x.vdc = vdc;

    rob_t R;
    R.nmod = nmod; R.Ich1 = Ich1; R.aL = aL; R.Ich2 = Ich2; R.kd2 = kd2;
    engine_decide(P, R, x, applied, next_state, jbest);
}
