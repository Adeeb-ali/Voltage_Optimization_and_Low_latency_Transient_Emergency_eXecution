// VOLTE virtual motor + fault injector (on-chip test bench).
// Simulates the detailed motor (float) with phase-A top switch stuck ON from t = 0.
//   mode 0: closed loop - every decision period sends the measured state to the
//           engine over AXI-Stream and applies its decision one period later.
//   mode 1: open loop  - applies a 4-segment option code (0 = short now; else stored-table pattern).
//   mode 2: replay     - streams nvec raw 160-bit state packets from DDR to the engine and
//           writes the decision packets back (bit-exact check against the C model).
// Waveform log (mode 0/1, log_en): per decision period 4 words: id, iq, vdc (float bits), applied.
#include "engine_hw.hpp"
#include "vmotor_core.hpp"
#include <etc/autopilot_ssdm_op.h>   // ap_wait()

#ifndef __SYNTHESIS__
void tb_engine_service(hls::stream<st_pkt_t>& st, hls::stream<dec_pkt_t>& dec);
#endif

// Send a state packet to the engine, then wait for its decision - in this order in hardware.
// The two streams carry no data dependence, so without the fixed-protocol region HLS may
// schedule the decision read before the packet write; on the board that deadlocks (the
// engine never receives a packet). C-sim and a pre-loaded co-sim cannot show this.
static inline dec_pkt_t engine_exchange(hls::stream<st_pkt_t>& st_out, hls::stream<dec_pkt_t>& dec_in, st_pkt_t p) {
#pragma HLS INLINE
    dec_pkt_t d;
    {
#pragma HLS PROTOCOL mode=fixed
        st_out.write(p);
        ap_wait();
#ifndef __SYNTHESIS__
        tb_engine_service(st_out, dec_in);
#endif
        d = dec_in.read();
    }
    return d;
}

static inline ap_uint<32> fbits(float f) {
#pragma HLS INLINE
    union { float f; unsigned u; } x; x.f = f; return x.u;
}

void volte_vmotor(hls::stream<st_pkt_t>& st_out, hls::stream<dec_pkt_t>& dec_in, ap_uint<32>* gmem,
                  float psi1, float psi5, float Ld, float Lq, float R, float satK, float invSatI2,
                  float Rimb, float Cdc, float vdrop, float w, float cw, float sw, float dt,
                  float id0, float iq0, float c0, float s0, float vdc0,
                  int mode, int opt, int nper, int ndec_max, int nsteps, int seg_steps, int nvec, int log_en,
                  float* pk_demag, float* vmax_out, float* ipk_out, int* ndec_out) {
#pragma HLS INTERFACE mode=axis port=st_out
#pragma HLS INTERFACE mode=axis port=dec_in
#pragma HLS INTERFACE mode=m_axi port=gmem offset=slave bundle=gmem depth=4096 max_widen_bitwidth=32
#pragma HLS INTERFACE mode=s_axilite port=gmem bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=psi1 bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=psi5 bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=Ld bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=Lq bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=R bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=satK bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=invSatI2 bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=Rimb bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=Cdc bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=vdrop bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=w bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=cw bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=sw bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=dt bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=id0 bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=iq0 bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=c0 bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=s0 bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=vdc0 bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=mode bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=opt bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=nper bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=ndec_max bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=nsteps bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=seg_steps bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=nvec bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=log_en bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=pk_demag bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=vmax_out bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=ipk_out bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=ndec_out bundle=ctrl
#pragma HLS INTERFACE mode=s_axilite port=return bundle=ctrl
    // test-bench model: speed is not critical, share floating-point units
#pragma HLS ALLOCATION operation instances=fmul limit=2
#pragma HLS ALLOCATION operation instances=fadd limit=2
#pragma HLS ALLOCATION operation instances=fsub limit=2
#pragma HLS ALLOCATION operation instances=fdiv limit=1

    if (mode == 2) {
    REPLAY:
        for (int v = 0; v < nvec; ++v) {
            // DDR read burst in its own loop (not flattened into REPLAY), then the ordered exchange.
#pragma HLS LOOP_FLATTEN off
            ap_uint<32> wd[5];
#pragma HLS ARRAY_PARTITION variable=wd complete
        RD:
            for (int k = 0; k < 5; ++k) {
#pragma HLS PIPELINE II=1
                wd[k] = gmem[5 * v + k];
            }
            st_pkt_t p = (wd[4], wd[3], wd[2], wd[1], wd[0]);
            gmem[5 * nvec + v] = engine_exchange(st_out, dec_in, p);
        }
        *ndec_out = nvec; *pk_demag = 0; *vmax_out = 0; *ipk_out = 0;
        return;
    }

    volte_vm::VmParams<float> m;
    m.psi1 = psi1; m.psi5 = psi5; m.Ld = Ld; m.Lq = Lq; m.R = R; m.satK = satK; m.invSatI2 = invSatI2;
    m.Rimb = Rimb; m.C = Cdc; m.vdrop = vdrop; m.w = w; m.cw = cw; m.sw = sw; m.dt = dt;
    volte_vm::VmState<float> x; x.id = id0; x.iq = iq0; x.c = c0; x.s = s0; x.vdc = vdc0;

    int seg[4];
    // option code 0..6560 = four base-9 digits. Small unsigned arithmetic: signed 32-bit
    // divisions became 64-bit DSP multiply chains that failed 100 MHz timing in Vivado.
    const ap_uint<13> o = (ap_uint<13>)opt;
    const ap_uint<10> q1 = o / 9, q2 = q1 / 9, q3 = q2 / 9;
    seg[3] = (int)(o - q1 * 9); seg[2] = (int)(q1 - q2 * 9); seg[1] = (int)(q2 - q3 * 9); seg[0] = (int)(q3 % 9);

    float pk = x.id < 0 ? -x.id : 0.0f, vmx = x.vdc, ipk = 0.0f;
    int applied = 0, next = 0, ndec = 0, kper = 0, period = 0, segc = 0, segi = 0;
STEP:
    for (int i = 0; i < nsteps; ++i) {
        if (kper == 0) {
            applied = next;
            if (mode == 0) {
                if (period < ndec_max) {
                    float ia[3]; volte_vm::toAbc(x, ia);
                    dec_pkt_t d = engine_exchange(st_out, dec_in,
                                                  pack_state(val_t(ia[0]), val_t(ia[1]), val_t(ia[2]), coef_t(x.c),
                                                             coef_t(x.s), val_t(x.vdc), ap_uint<4>(applied)));
                    next = (int)d.range(3, 0);
                    ++ndec;
                } else next = 0;
            }
            if (log_en && period < 1000) {
                gmem[4 * period + 0] = fbits(x.id);
                gmem[4 * period + 1] = fbits(x.iq);
                gmem[4 * period + 2] = fbits(x.vdc);
                gmem[4 * period + 3] = applied;
            }
            ++period;
        }
        if (++kper == nper) kper = 0;
        int st;
        if (mode == 1) {
            st = segi < 4 ? seg[segi] : 0;
            if (++segc == seg_steps) { segc = 0; ++segi; }
        } else st = applied;
        // leg codes of B / C from a lookup table (no divider on the step path)
        static const ap_uint<2> LB[16] = {0, 0, 0, 1, 1, 1, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2};
        static const ap_uint<2> LC[16] = {0, 1, 2, 0, 1, 2, 0, 1, 2, 0, 1, 2, 0, 1, 2, 0};
        const ap_uint<4> sti = (ap_uint<4>)st;
        int g[3] = {0, (int)LB[sti], (int)LC[sti]};
        volte_vm::step(m, x, g);
        float nd = -x.id; if (nd > pk) pk = nd;
        if (x.vdc > vmx) vmx = x.vdc;
        float ia[3]; volte_vm::toAbc(x, ia);
        for (int k = 0; k < 3; ++k) { float a = volte_vm::vabs(ia[k]); if (a > ipk) ipk = a; }
    }
    *pk_demag = pk; *vmax_out = vmx; *ipk_out = ipk; *ndec_out = ndec;
}
