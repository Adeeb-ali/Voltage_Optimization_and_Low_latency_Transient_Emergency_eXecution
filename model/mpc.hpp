// VOLTE engine v2: closed-loop flux-steering predictive shutdown.
// Every Ts the engine predicts, with its simple model, the result of each of the
// 9 legal B/C leg states (depth D lookahead) and applies the best first state.
// Cost = predicted peak demagnetising current if the motor were shorted at the end
// of the lookahead: after an upper ASC the stator flux rotates on a circle, so
// peak(-id) ~= (psi_pm + |psi|) / Ld.  Constraint: Vdc <= VLIM - margin.
#pragma once
#include "motor.hpp"
#include <functional>

namespace volte {

struct MpcCfg {
    double Ts      = 1e-6;    // decision period
    int    depth   = 1;       // lookahead depth (1 => 9 candidates, 2 => 81)
    int    sub     = 2;       // engine Euler/Heun sub-steps per Ts
    double tmax    = 200e-6;  // hand over to permanent ASC after this
    double vmargin = 30.0;    // V below the 900 V limit
    double tdet    = 0.0;     // detection delay (ASC until first decision)
    double hyst    = 0.0;     // A: leave the short only if predicted gain exceeds this
};

// predicted terminal cost
inline double tailPeak(const MotorParams& E, const State& s) {
    double pd = E.Ld * s.id + E.psi1, pq = E.Lq * s.iq;
    return (E.psi1 + std::sqrt(pd * pd + pq * pq)) / E.Ld;
}

struct MpcEngine {
    MotorParams E; MpcCfg c; double w;
    // returns best first state for depth-limited search from state s
    double search(const State& s, int d, int& first, double peakSoFar, double* jasc = nullptr) const {
        double best = INF_COST; first = 0;
        for (int st = 0; st < NSTATE; ++st) {
            State y = s; double pk = peakSoFar; bool bad = false;
            Gates g = stateGates(st);
            for (int k = 0; k < c.sub; ++k) {
                step(E, w, y, g, c.Ts / c.sub);
                pk = std::max(pk, -y.id);
                if (y.vdc > 900.0 - c.vmargin) bad = true;
            }
            if (bad) continue;
            double j;
            if (d > 1) { int f2; j = search(y, d - 1, f2, pk); }
            else j = std::max(pk, tailPeak(E, y));
            if (st == 0 && jasc) *jasc = j;
            if (j < best - 1e-9) { best = j; first = st; }
        }
        return best;
    }
    static constexpr double INF_COST = 1e30;
    int decide(const State& predicted) const {
        int f; double j0 = INF_COST; double j = search(predicted, c.depth, f, 0.0, &j0);
        if (j >= INF_COST) return 0;   // nothing safe: short
        if (f != 0 && j0 < INF_COST && j > j0 - c.hyst) return 0;
        return f;
    }
};

// Closed-loop run on the "true" motor. decider(measured state, applied) -> next state;
// the decision is applied one period later (compute delay).
using Decider = std::function<int(const State&, int)>;
inline Result runLoop(const MotorParams& truth, double w, State x, double Ts, double tmax,
                      double dt, double twin, const std::function<State(const State&)>& measure,
                      const Decider& decider, std::vector<uint8_t>* trace = nullptr) {
    Result r{std::max(0.0, -x.id), 0, x.vdc};
    int applied = 0, next = 0;
    int nper = (int)std::lround(Ts / dt);
    int n = (int)std::lround(twin / dt);
    for (int i = 0; i < n; ++i) {
        double t = i * dt;
        if (i % nper == 0) {
            applied = next;
            if (t < tmax) next = decider(measure(x), applied); else next = 0;
            if (trace) trace->push_back((uint8_t)applied);
        }
        step(truth, w, x, stateGates(applied), dt);
        r.demag = std::max(r.demag, -x.id);
        double ia[3]; dq_to_abc(x.id, x.iq, x.theta, ia);
        for (int k = 0; k < 3; ++k) r.ipk = std::max(r.ipk, std::fabs(ia[k]));
        r.vmax = std::max(r.vmax, x.vdc);
    }
    return r;
}

inline Result runMpc(const MotorParams& truth, const MotorParams& E, double w, State x,
                     const MpcCfg& c, double dt, double twin,
                     const std::function<State(const State&)>& measure) {
    MpcEngine eng{E, c, w};
    auto dec = [&](const State& m, int applied) {
        State p = m; Gates g = stateGates(applied);
        for (int k = 0; k < c.sub; ++k) step(E, w, p, g, c.Ts / c.sub);
        return eng.decide(p);
    };
    return runLoop(truth, w, x, c.Ts, c.tmax, dt, twin, measure, dec);
}

} // namespace volte
