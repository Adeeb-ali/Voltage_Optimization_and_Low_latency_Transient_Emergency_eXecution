// Test-case generation and conditions shared by the study programs.
#pragma once
#include "motor.hpp"
#include <vector>
#include <random>
#include <string>
#include <cstdio>

namespace volte {

struct Case {
    double rpm, w, load, mode;   // load fraction, mode +1 drive / -1 brake
    double thetaDeg;
    State  x0;                   // true state at detection
    State  meas;                 // what the controller measures (angle error etc.)
    double Tcmd;                 // commanded torque (what a table can index on)
};

struct Condition {
    std::string name;
    double psiScale = 1.0;   // magnet temperature (true motor)
    double LScale   = 1.0;   // inductance change (true motor)
    double Rimb     = 0.0;   // unbalanced phase C resistance (true motor)
    double curDev   = 0.0;   // radius of random current deviation at detection, A
    double angErrDeg= 0.0;   // measured-angle error amplitude (uniform +-), deg
};

inline std::vector<Condition> allConditions() {
    std::vector<Condition> v;
    v.push_back({"nominal"});
    { Condition c{"hot_magnets"}; c.psiScale = 0.9; v.push_back(c); }
    { Condition c{"L_minus20"};  c.LScale = 0.8; v.push_back(c); }
    { Condition c{"hot_and_L"};  c.psiScale = 0.9; c.LScale = 0.8; v.push_back(c); }
    { Condition c{"unusual_currents"}; c.curDev = 250; v.push_back(c); }
    { Condition c{"angle_error_3deg"}; c.angErrDeg = 3; v.push_back(c); }
    { Condition c{"unbalanced"}; c.Rimb = 0.010; v.push_back(c); }
    { Condition c{"combined"}; c.psiScale = 0.9; c.LScale = 0.9; c.curDev = 150; c.angErrDeg = 2; v.push_back(c); }
    return v;
}

inline MotorParams trueMotor(const Condition& c) {
    MotorParams m = referenceParams();
    m.psi1 *= c.psiScale; m.psi5 *= c.psiScale;
    m.Ld *= c.LScale; m.Lq *= c.LScale;
    m.Rimb = c.Rimb;
    return m;
}

const double SPEEDS[3] = {30000, 45000, 60000};
const double LOADS[2]  = {0.5, 1.0};

// angleOffsetDeg = 0 for test set, 5 for training set (angles never shared).
inline std::vector<Case> makeCases(const Condition& c, double angleOffsetDeg, unsigned seed) {
    std::mt19937 rng(seed);
    std::uniform_real_distribution<double> U(-1, 1);
    MotorParams nom = referenceParams();     // controller's view of the op-point
    MotorParams tru = trueMotor(c);
    std::vector<Case> out;
    for (int si = 0; si < 3; ++si)
        for (int li = 0; li < 2; ++li)
            for (int mi = 0; mi < 2; ++mi)
                for (int a = 0; a < 36; ++a) {
                    Case k;
                    k.rpm = SPEEDS[si]; k.w = rpm2w(k.rpm, nom.p);
                    k.load = LOADS[li]; k.mode = mi == 0 ? 1 : -1;
                    k.thetaDeg = a * 10 + angleOffsetDeg;
                    double Tmax = maxTorque(nom, k.w);
                    k.Tcmd = k.mode * k.load * Tmax;
                    OpPoint op = operatingPoint(nom, k.w, k.Tcmd);  // current controller tracks the command
                    double id = op.id, iq = op.iq;
                    if (c.curDev > 0) {           // uniform in a disk
                        double r, s;
                        do { r = U(rng); s = U(rng); } while (r * r + s * s > 1);
                        id += c.curDev * r; iq += c.curDev * s;
                    }
                    double th = k.thetaDeg * PI / 180;
                    k.x0 = State{id, iq, th, tru.Vdc0};
                    k.meas = k.x0;
                    if (c.angErrDeg > 0) {
                        double e = U(rng) * c.angErrDeg * PI / 180;
                        // the drive measures angle with error e; it computes id/iq with the same wrong angle
                        double ia[3]; dq_to_abc(id, iq, th, ia);
                        k.meas.theta = th + e;
                        abc_to_dq(ia, k.meas.theta, k.meas.id, k.meas.iq);
                    }
                    (void)tru;
                    out.push_back(k);
                }
    return out;
}

} // namespace volte
