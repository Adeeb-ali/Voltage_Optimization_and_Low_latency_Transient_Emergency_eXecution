"""VOLTE - PYNQ driver for the on-chip shutdown test system (PYNQ-Z2, PYNQ 2.5+).

Hardware (one bitstream, 100 MHz fabric clock):
  volte_vmotor      virtual motor + fault injector (HLS, AXI-Lite + m_axi to DDR)
  volte_engine_axis closed-loop shutdown engine (HLS, free running, AXI-Stream)
  volte_latmon      Verilog latency monitor on the vmotor <-> engine fast path
  axi_gpio (dual)   latency readout: ch1 = {max[31:16], last[15:0]} cycles, ch2 = decision count
  axi_gpio (1 bit)  clear of the latency monitor

Register maps come from the HLS-generated drivers (xvolte_vmotor_hw.h, xvolte_engine_axis_hw.h).
Fixed-point formats match HLS/src/volte_engine.h; values are truncated like ap_fixed (AP_TRN),
so the engine parameters written here are bit-identical to the C++ test bench.
"""
import json
import math
import os
import struct
import time

import numpy as np
from pynq import MMIO, Overlay

try:
    from pynq import allocate as _allocate
except ImportError:  # very old PYNQ
    _allocate = None

CLK_HZ = 100e6        # FCLK0
TS = 1e-6             # engine decision period
DT = 0.1e-6           # virtual-motor integration step on chip
TSEG = 5e-6           # open-loop option segment length
TMAX = 100e-6         # engine active window, then permanent short
NSUB = 2              # engine Euler sub-steps per period (VOLTE_NSUB)
BUF_WORDS = 8192      # DDR buffer shared with the virtual motor (gmem)

MODE_CLOSED, MODE_OPEN, MODE_REPLAY = 0, 1, 2

# volte_vmotor AXI-Lite map
VM = dict(CTRL=0x00, GIE=0x04, IER=0x08, ISR=0x0C, GMEM_LO=0x10, GMEM_HI=0x14,
          psi1=0x1C, psi5=0x24, Ld=0x2C, Lq=0x34, R=0x3C, satK=0x44, invSatI2=0x4C, Rimb=0x54,
          Cdc=0x5C, vdrop=0x64, w=0x6C, cw=0x74, sw=0x7C, dt=0x84, id0=0x8C, iq0=0x94,
          c0=0x9C, s0=0xA4, vdc0=0xAC, mode=0xB4, opt=0xBC, nper=0xC4, ndec_max=0xCC,
          nsteps=0xD4, seg_steps=0xDC, nvec=0xE4, log_en=0xEC,
          fault=0xF4, cdth=0xFC, sdth=0x104, gb=0x10C, ob=0x114, recon=0x11C, noise=0x124, seed=0x12C,
          ndet=0x134, pk_demag=0x13C, vmax_out=0x14C, ipk_out=0x15C, ndec_out=0x16C)
# volte_engine_axis AXI-Lite map
ENG = dict(kL=0x10, kLR=0x18, Ich=0x20, ewl=0x28, kC=0x30, cr=0x38, sr=0x40, vlim=0x48, hyst=0x50,
           fault=0x58, relsh=0x60)
# extra registers of the robust engine IP (offsets from xvolte_engine_axis_hw.h of that build)
ENG_ROBUST = dict(nmod=0x68, Ich1=0x70, aL=0x78, Ich2=0x80, kd2=0x88)

FAULT_TOP_ON, FAULT_TOP_OFF = 0, 1

# legal leg states with phase-A top stuck on: state = 3*legB + legC, leg code 0=top 1=bottom 2=off
STATE_NAMES = ["B+ C+ (short)", "B+ C-", "B+ off", "B- C+", "B- C-", "B- off", "off C+", "off C-", "off off"]
# phase-A top stuck off: states 0-8 with A on its bottom switch, 9-17 with A off;
# B / C codes in the order bottom, top, off (state 0 = lower short)
_ORD = ["-", "+", " off"]
STATE_NAMES_OFF = ["A%s B%s C%s" % (a, _ORD[(s % 9) // 3], _ORD[s % 3]) for a, rng in (("-", range(9)), (" off", range(9, 18))) for s in rng]
STATE_NAMES_OFF[0] += " (short)"


# ---------------------------------------------------------------- number formats
def _fixed(v, frac, bits, signed, name):
    """double -> raw ap_fixed bits, truncation toward -inf like ap_fixed's default AP_TRN."""
    raw = int(math.floor(v * (1 << frac)))
    lo, hi = (-(1 << (bits - 1)), (1 << (bits - 1)) - 1) if signed else (0, (1 << bits) - 1)
    if raw < lo or raw > hi:
        raise ValueError("%s = %g does not fit its %d-bit fixed-point register" % (name, v, bits))
    return raw & ((1 << bits) - 1)


def val_t(v, name="val"):     # ap_fixed<25,13>
    return _fixed(v, 12, 25, True, name)


def coef_t(v, name="coef"):   # ap_fixed<18,2>
    return _fixed(v, 16, 18, True, name)


def gain_t(v, name="gain"):   # ap_ufixed<18,-4>
    return _fixed(v, 22, 18, False, name)


def f32_bits(v):
    return struct.unpack("<I", struct.pack("<f", float(v)))[0]


def bits_f32(u):
    return struct.unpack("<f", struct.pack("<I", int(u) & 0xFFFFFFFF))[0]


def val_from_raw(raw25):
    raw25 &= (1 << 25) - 1
    if raw25 & (1 << 24):
        raw25 -= 1 << 25
    return raw25 / 4096.0


def rpm2w(rpm, pole_pairs=4):
    """electrical rad/s, same operation order as model/motor.hpp."""
    return rpm / 60.0 * 2 * math.pi * pole_pairs


def auto_window(w, tstart=TMAX + TS):
    """simulation window used by the reference model (model/motor.hpp autoWindow)."""
    return max(tstart + 1.25 * (2 * math.pi / w), 300e-6)


# ---------------------------------------------------------------- data files
def load_cases(path="volte_cases.json"):
    with open(path) as f:
        return json.load(f)


def load_golden(path="golden_replay.csv"):
    d = np.loadtxt(path, delimiter=",", skiprows=1, dtype=np.uint64)
    return d[:, :5].astype(np.uint32), d[:, 5].astype(np.uint32)


# ---------------------------------------------------------------- driver
class Volte(object):
    def __init__(self, bitfile=None, download=True, robust=None):
        """robust: None = detect the robust-engine registers from the .hwh; True / False to force."""
        here = os.path.dirname(os.path.abspath(__file__))
        self.bitfile = bitfile or os.path.join(here, "volte_oc.bit")
        if not os.path.isabs(self.bitfile) and not os.path.exists(self.bitfile):
            self.bitfile = os.path.join(here, self.bitfile)
        self.overlay = Overlay(self.bitfile, download=download)
        if download:
            # PYNQ 2.5 leaves FCLK0 at its boot value (62.5 MHz) instead of the 100 MHz in the .hwh;
            # the design is timed for, and latency is reported at, 100 MHz.
            from pynq import Clocks
            Clocks.fclk0_mhz = CLK_HZ / 1e6
        ips = self.overlay.ip_dict
        self.names = {}
        self.names["vmotor"] = self._find(ips, "volte_vmotor")
        self.names["engine"] = self._find(ips, "volte_engine_axis")
        self.names["gpio_lat"], self.names["gpio_clr"] = self._find_gpios(ips)
        self.vm = self._mmio(ips[self.names["vmotor"]])
        self.eng = self._mmio(ips[self.names["engine"]])
        # robust-engine bitstream: the engine IP has the extra registers (read from the .hwh)
        regs = ips[self.names["engine"]].get("registers", {})
        self.robust = any(str(k).lower().startswith("nmod") for k in regs) if robust is None else bool(robust)
        self.glat = self._mmio(ips[self.names["gpio_lat"]])
        self.gclr = self._mmio(ips[self.names["gpio_clr"]])
        self.addresses = dict((k, hex(ips[v]["phys_addr"])) for k, v in self.names.items())
        self.buf = self._alloc(BUF_WORDS)
        addr = int(self.buf.physical_address)
        self.vm.write(VM["GMEM_LO"], addr & 0xFFFFFFFF)
        self.vm.write(VM["GMEM_HI"], (addr >> 32) & 0xFFFFFFFF)
        self.engine_params = None
        self.clear_latency()

    # -- discovery ---------------------------------------------------------
    @staticmethod
    def _find(ips, key):
        # match the IP type (VLNV "vendor:library:NAME:version") first, then the instance name
        for name, ip in ips.items():
            if (":%s:" % key) in str(ip.get("type", "")):
                return name
        for name in ips:
            if name.startswith(key):
                return name
        raise RuntimeError("IP '%s' not found in the overlay; IPs present: %s" % (key, sorted(ips)))

    @staticmethod
    def _find_gpios(ips):
        gp = sorted(n for n, ip in ips.items() if "axi_gpio" in str(ip.get("type", "")) or "gpio" in n)
        if len(gp) < 2:
            raise RuntimeError("expected two AXI GPIOs (latency + clear), found %s" % gp)
        lat = [n for n in gp if "lat" in n]
        clr = [n for n in gp if "clr" in n or "clear" in n]
        if lat and clr:
            return lat[0], clr[0]
        # Fall back to the GPIO parameters: the latency GPIO is the dual-channel one
        dual = [n for n in gp if str(ips[n].get("parameters", {}).get("C_IS_DUAL", "")) == "1"]
        if len(dual) == 1:
            other = [n for n in gp if n != dual[0]][0]
            return dual[0], other
        return gp[0], gp[1]   # GUI default naming: axi_gpio_0 = latency, axi_gpio_1 = clear

    @staticmethod
    def _mmio(ip):
        return MMIO(ip["phys_addr"], ip["addr_range"])

    @staticmethod
    def _alloc(n):
        if _allocate is not None:
            return _allocate(shape=(n,), dtype=np.uint32)
        from pynq import Xlnk
        return Xlnk().cma_array(shape=(n,), dtype=np.uint32)

    def _sync_to_device(self):
        if hasattr(self.buf, "flush"):
            self.buf.flush()

    def _sync_from_device(self):
        if hasattr(self.buf, "invalidate"):
            self.buf.invalidate()

    # -- engine ------------------------------------------------------------
    def set_engine(self, w, L=38e-6, psi=0.024, R=5e-3, C=150e-6, vlim=870.0, hyst=1.0, Ts=TS,
                   fault=FAULT_TOP_ON, relsh=0, nmod=1, rl=0.8, rp=0.9):
        """Motor values the engine predicts with (same formulas as export_cases.cpp hwParams).
        fault: FAULT_TOP_ON (9 states) or FAULT_TOP_OFF (18 states).
        relsh: leave the short only if the gain beats J(short) / 2**relsh (9 = 0.2 %, 0 = off).
        nmod: 1 = plain engine; 3 = robust check (also needs the robust bitstream): every candidate
              must beat the short under the nominal model, an inductance-low model (L x rl) and a
              flux-low model (psi x rp). Recommended: nmod=3, relsh=10. Stuck OFF always uses 1."""
        h = Ts / NSUB
        p = dict(kL=h / L, kLR=h * R / L, Ich=psi / L, ewl=w * psi, kC=h / C,
                 cr=math.cos(w * h), sr=math.sin(w * h), vlim=vlim, hyst=hyst)
        raw = dict(kL=gain_t(p["kL"], "kL"), kLR=gain_t(p["kLR"], "kLR"), Ich=val_t(p["Ich"], "Ich"),
                   ewl=val_t(p["ewl"], "ewl"), kC=gain_t(p["kC"], "kC"), cr=coef_t(p["cr"], "cr"),
                   sr=coef_t(p["sr"], "sr"), vlim=val_t(p["vlim"], "vlim"), hyst=val_t(p["hyst"], "hyst"))
        raw["fault"] = int(fault) & 1
        raw["relsh"] = int(relsh) & 0xF
        regs = dict(ENG, **ENG_ROBUST) if getattr(self, "robust", False) else ENG
        if nmod > 1 and regs is ENG:
            raise RuntimeError("nmod=%d needs the robust bitstream (volte_robust.bit); this one has the plain engine" % nmod)
        if regs is not ENG:
            # robust models (same formulas as RobustParams in hls/src/engine_core.hpp):
            # model 1 = inductance L x rl, model 2 = magnet flux psi x rp
            raw.update(nmod=int(nmod) & 3, Ich1=val_t(psi / (L * rl), "Ich1"), aL=coef_t(1.0 / rl, "aL"),
                       Ich2=val_t(psi * rp / L, "Ich2"), kd2=val_t(p["kL"] * w * psi * (rp - 1.0), "kd2"))
        for k, v in raw.items():
            self.eng.write(regs[k], v)
        p.update(fault=raw["fault"], relsh=raw["relsh"], nmod=raw.get("nmod", 1))
        self.engine_params = p
        return raw

    def set_engine_for(self, cond, case, fault=FAULT_TOP_ON, relsh=0, nmod=1, told=True):
        """told=False: the engine keeps the nominal motor values even when the true motor changed."""
        m = cond["motor"]
        L = cond["engine_L"] if told else cond.get("nominal_L", 38e-6)
        psi = cond["engine_psi"] if told else cond.get("nominal_psi", 0.024)
        return self.set_engine(case["w"], L=L, psi=psi, R=m["engine_R"], C=m["engine_C"],
                               vlim=cond.get("vlim_engine", 870.0), hyst=cond.get("hyst", 1.0),
                               fault=fault, relsh=relsh, nmod=nmod)

    # -- latency monitor ---------------------------------------------------
    def clear_latency(self):
        self.gclr.write(0x0, 1)
        self.gclr.write(0x0, 0)

    def latency(self):
        """{'last','max'} in clock cycles, 'count' decisions since the last clear, *_us in microseconds."""
        v = self.glat.read(0x0)
        cnt = self.glat.read(0x8)
        last, mx = v & 0xFFFF, (v >> 16) & 0xFFFF
        return dict(last=last, max=mx, count=cnt, last_us=last / CLK_HZ * 1e6, max_us=mx / CLK_HZ * 1e6)

    # -- virtual motor -----------------------------------------------------
    def _wf(self, name, v):
        self.vm.write(VM[name], f32_bits(v))

    def _wi(self, name, v):
        self.vm.write(VM[name], int(v) & 0xFFFFFFFF)

    def _rf(self, name):
        return bits_f32(self.vm.read(VM[name]))

    def is_idle(self):
        return bool(self.vm.read(VM["CTRL"]) & 0x4)

    def _start_and_wait(self, timeout=5.0):
        if not self.is_idle():
            raise RuntimeError("virtual motor is busy (a previous run did not finish) - reload the overlay")
        self._sync_to_device()
        t0 = time.time()
        self.vm.write(VM["CTRL"], 0x1)
        while not (self.vm.read(VM["CTRL"]) & 0x2):        # ap_done (clear on read)
            if time.time() - t0 > timeout:
                raise TimeoutError("virtual motor did not finish within %.1f s "
                                   "(engine not answering? reload the overlay)" % timeout)
        dt = time.time() - t0
        self._sync_from_device()
        return dt

    def set_motor(self, m):
        """True motor values of the virtual motor (a condition's 'motor' dict from volte_cases.json)."""
        self._wf("psi1", m["psi1"]); self._wf("psi5", m["psi5"]); self._wf("Ld", m["Ld"]); self._wf("Lq", m["Lq"])
        self._wf("R", m["R"]); self._wf("satK", m["satK"]); self._wf("invSatI2", 1.0 / (m["satI"] * m["satI"]))
        self._wf("Rimb", m["Rimb"]); self._wf("Cdc", m["C"]); self._wf("vdrop", m["vdrop"])

    def set_measurement(self, angle_err_deg=0.0, gb=1.0, ob=0.0, recon=False, noise=0.0, seed=1, ndet=0):
        """What the engine sees: rotor angle error, phase-B current sensor gain / offset (recon =
        rebuild i_b from the sum check), +-noise A uniform on every current, ndet periods of short
        before the engine takes over (fault detection time)."""
        a = math.radians(angle_err_deg)
        self._wf("cdth", math.cos(a)); self._wf("sdth", math.sin(a))
        self._wf("gb", gb); self._wf("ob", ob); self._wi("recon", 1 if recon else 0)
        self._wf("noise", noise); self._wi("seed", seed); self._wi("ndet", ndet)

    def run(self, cond, case, mode, opt=0, log=True, set_engine=True, fault=FAULT_TOP_ON, relsh=0, meas=None,
            nmod=1, told=True):
        """One fault on the virtual motor.
        mode MODE_CLOSED: the engine decides every 1 us for 100 us, then permanent short.
        mode MODE_OPEN  : option code opt (0 = short now, otherwise a 4 x 5 us stored-table pattern;
                          base 9 for FAULT_TOP_ON, base 18 for FAULT_TOP_OFF).
        meas: dict for set_measurement (None = ideal sensors, no detection delay).
        Returns peak demagnetising current, max DC-link voltage, peak current, decisions, the log and
        the reaction time (first period that leaves the short, in us after the fault)."""
        w = case["w"]
        nsteps = int(round(case.get("twin", auto_window(w)) / DT))
        if set_engine and mode == MODE_CLOSED:
            self.set_engine_for(cond, case, fault=fault, relsh=relsh, nmod=nmod, told=told)
        self._wi("fault", fault)
        self.set_measurement(**(meas or {}))
        self.set_motor(cond["motor"])
        self._wf("w", w); self._wf("cw", math.cos(w * DT)); self._wf("sw", math.sin(w * DT)); self._wf("dt", DT)
        self._wf("id0", case["id0"]); self._wf("iq0", case["iq0"])
        self._wf("c0", math.cos(case["theta"])); self._wf("s0", math.sin(case["theta"])); self._wf("vdc0", case["vdc0"])
        self._wi("mode", mode); self._wi("opt", opt)
        self._wi("nper", int(round(TS / DT))); self._wi("ndec_max", int(round(TMAX / TS)))
        self._wi("nsteps", nsteps); self._wi("seg_steps", int(round(TSEG / DT)))
        self._wi("nvec", 0); self._wi("log_en", 1 if log else 0)
        t = self._start_and_wait()
        out = dict(pk=self._rf("pk_demag"), vmax=self._rf("vmax_out"), ipk=self._rf("ipk_out"),
                   ndec=self.vm.read(VM["ndec_out"]), seconds=t)
        if log:
            nper = min(int(math.ceil(nsteps / round(TS / DT))), 1000)
            raw = np.array(self.buf[:4 * nper], dtype=np.uint32).reshape(nper, 4)
            f = raw[:, :3].copy().view(np.float32)
            out["t_us"] = np.arange(nper) * TS * 1e6
            out["id"], out["iq"], out["vdc"] = f[:, 0].astype(float), f[:, 1].astype(float), f[:, 2].astype(float)
            out["state"] = raw[:, 3].astype(int)
            moved = np.nonzero(out["state"] != 0)[0]
            out["reaction_us"] = float(out["t_us"][moved[0]]) if len(moved) else None
        return out

    def replay(self, words):
        """Mode 2: stream raw 160-bit state packets (N x 5 words) through the engine, return N decisions."""
        words = np.asarray(words, dtype=np.uint32)
        n = words.shape[0]
        if 6 * n > BUF_WORDS:
            raise ValueError("at most %d vectors per replay" % (BUF_WORDS // 6))
        self.buf[:5 * n] = words.reshape(-1)
        self.buf[5 * n:6 * n] = 0
        self._wi("mode", MODE_REPLAY); self._wi("nvec", n); self._wi("log_en", 0)
        self._start_and_wait()
        return np.array(self.buf[5 * n:6 * n], dtype=np.uint32)

    def close(self):
        if hasattr(self.buf, "freebuffer"):
            self.buf.freebuffer()


def decode_decision(d):
    """decision packet -> (next_state, predicted peak current J of the chosen state in A)."""
    d = int(d)
    return d & 0x1F, val_from_raw(d >> 5)


def golden_engine_params(vol):
    """Engine values the golden replay vectors were made with (tb_vmotor.cpp: 60k rpm, nominal motor)."""
    return vol.set_engine(rpm2w(60000, 4), L=38e-6, psi=0.024, R=5e-3, C=150e-6, vlim=870.0, hyst=1.0)
