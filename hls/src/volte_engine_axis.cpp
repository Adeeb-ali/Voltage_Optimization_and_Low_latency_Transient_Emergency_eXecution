// VOLTE engine - free-running AXI-Stream version for the on-chip system.
// Direct-wire fast path: state packets in, decisions out; motor values via AXI-Lite.
// nmod = 3 turns on the robust check (models 1 and 2); nmod = 1 is the plain engine.
#include "engine_hw.hpp"

void volte_engine_axis(hls::stream<st_pkt_t>& st_in, hls::stream<dec_pkt_t>& dec_out,
                       gain_t kL, gain_t kLR, val_t Ich, val_t ewl, gain_t kC, coef_t cr, coef_t sr,
                       val_t vlim, val_t hyst, ap_uint<1> fault, ap_uint<4> relsh,
                       ap_uint<2> nmod, val_t Ich1, coef_t aL, val_t Ich2, val_t kd2) {
#pragma HLS INTERFACE mode=axis port=st_in
#pragma HLS INTERFACE mode=axis port=dec_out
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
#pragma HLS INTERFACE mode=ap_ctrl_none port=return
    volte_hw::EngParams<val_t, coef_t, gain_t> P;
    P.kL = kL; P.kLR = kLR; P.Ich = Ich; P.ewl = ewl; P.kC = kC; P.cr = cr; P.sr = sr;
    P.vlim = vlim; P.hyst = hyst; P.eps = val_t(0.5); P.fault = fault; P.relShift = relsh;
    volte_hw::EngState<val_t, coef_t> x; leg_state_t applied;
    unpack_state(st_in.read(), x, applied);
    leg_state_t nx; val_t jb;
    rob_t R;
    R.nmod = nmod; R.Ich1 = Ich1; R.aL = aL; R.Ich2 = Ich2; R.kd2 = kd2;
    engine_decide(P, R, x, applied, &nx, &jb);
    dec_out.write(pack_decision(nx, jb));
}
