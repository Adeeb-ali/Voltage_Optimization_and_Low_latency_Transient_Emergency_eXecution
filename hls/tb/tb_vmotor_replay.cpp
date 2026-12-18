// RTL co-simulation testbench for volte_vmotor replay mode (mode 2) only.
// The engine is not part of the DUT, so its decisions are computed up front with the
// C engine and pre-loaded into dec_in; the test checks that the DUT reads every state
// packet from DDR, sends it on st_out unchanged, and writes each decision back.
#include "../src/engine_hw.hpp"
#include <cmath>
#include <cstdio>
#include <random>
#include <vector>

void volte_vmotor(hls::stream<st_pkt_t>&, hls::stream<dec_pkt_t>&, ap_uint<32>*,
                  float, float, float, float, float, float, float, float, float, float, float, float, float, float,
                  float, float, float, float, float, int, int, int, int, int, int, int, int,
                  int, float, float, float, float, int, float, int, int,
                  float*, float*, float*, int*);
void volte_engine_axis(hls::stream<st_pkt_t>&, hls::stream<dec_pkt_t>&, gain_t, gain_t, val_t, val_t, gain_t,
                       coef_t, coef_t, val_t, val_t, ap_uint<1>, ap_uint<4>);
void tb_engine_service(hls::stream<st_pkt_t>&, hls::stream<dec_pkt_t>&) {}   // decisions are pre-loaded

int main() {
    const int NV = 8;
    const double w = 60000 / 60.0 * 2 * 3.14159265358979323846 * 4, h = 0.5e-6, L = 38e-6, psi = 0.024;
    std::mt19937 rng(7); std::uniform_real_distribution<double> U(-1, 1);
    std::vector<ap_uint<32>> gmem(4096, 0);
    std::vector<st_pkt_t> sent(NV);
    std::vector<dec_pkt_t> expect(NV);
    hls::stream<st_pkt_t> st; hls::stream<dec_pkt_t> dec;
    for (int v = 0; v < NV; ++v) {
        double th = U(rng) * 3.14159265, ia = 300 * U(rng), ib = 300 * U(rng);
        st_pkt_t p = pack_state(val_t(ia), val_t(ib), val_t(-ia - ib), coef_t(std::cos(th)), coef_t(std::sin(th)),
                                val_t(800 + 60 * U(rng)), leg_state_t(v % 9));
        sent[v] = p;
        for (int k = 0; k < 5; ++k) gmem[5 * v + k] = p.range(32 * k + 31, 32 * k);
        hls::stream<st_pkt_t> s1; hls::stream<dec_pkt_t> d1; s1.write(p);
        volte_engine_axis(s1, d1, gain_t(h / L), gain_t(h * 5e-3 / L), val_t(psi / L), val_t(w * psi), gain_t(h / 150e-6),
                          coef_t(std::cos(w * h)), coef_t(std::sin(w * h)), val_t(870.0), val_t(1.0), ap_uint<1>(0), ap_uint<4>(0));
        expect[v] = d1.read();
        dec.write(expect[v]);
    }
    float pk, vmx, ipk; int nd;
    volte_vmotor(st, dec, gmem.data(), 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
                 2, 0, 0, 0, 0, 0, NV, 0, 0, 1, 0, 1, 0, 0, 0, 1, 0, &pk, &vmx, &ipk, &nd);
    int bad = 0;
    for (int v = 0; v < NV; ++v) {
        if (st.empty() || st.read() != sent[v]) ++bad;
        if (gmem[5 * NV + v] != expect[v]) ++bad;
    }
    if (nd != NV) ++bad;
    std::printf("replay: %d vectors, %d mismatches\n", NV, bad);
    std::printf(bad ? "TB FAIL\n" : "TB PASS\n");
    return bad;
}
