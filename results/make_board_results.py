import json, re, sys, os
os.chdir(sys.argv[1])
B = "jupyter/volte2/board_run_stride1/"
A = json.load(open(B + "results_optimisation.json")); R = A["results"]
SM = json.load(open(B + "results_sensor_margin.json"))["results"]
BL = json.load(open(B + "results_blind.json"))
LS = json.load(open(B + "results_Lsweep.json"))
H = open("results/headroom_all.txt").read()


def ceil(tmax):
    key = "tmax %d us" % tmax
    if key not in H:
        return {}
    sec = H.split(key)[1].split("headroom:")[0]
    out = {}
    for m in re.finditer(r"\[(\w+)\] 432 cases[^\n]*\n((?:  [^\n]*\n)*)", sec):
        r = re.search(r"roll2\s+cut\s+([\d.]+)", m.group(2))
        if r:
            out[m.group(1)] = float(r.group(1))
    return out


C100, C250 = ceil(100), ceil(250)
by = lambda k: {r["cond"]: r for r in R[k]}
ON, ONM, OFF = by("top_on"), by("top_on_margin"), by("top_off")
SR = {r["cond"]: r for r in SM["sensor_recon"]}; SRM = {r["cond"]: r for r in SM["sensor_recon_margin"]}
RAW = {r["cond"]: r for r in SM["sensor_raw"]}; RAWM = {r["cond"]: r for r in SM["sensor_raw_margin"]}
conds = [r["cond"] for r in R["top_on"]]
bl = {r["cond"]: r for r in BL["blind"]}; blm = {r["cond"]: r for r in BL["blind_margin"]}
mn = lambda xs: min(xs); mx = lambda xs: max(xs)
f = lambda r: "%.2f %%, %d worse (%.2f %%)" % (r["cut"], r["worse"], r["max_worse"])
ratio = {c: 100 * ON[c]["cut"] / C100[c] for c in conds}

L = []; w = L.append
w("# VOLTE board results: optimisation build, all faults (PYNQ-Z2, 100 MHz)\n")
w("Date: 2026-12-19. Bitstream: `jupyter/volte2/volte.bit` (first build); timing-fixed version `jupyter/volte2/volte_oc.bit`.")
w("Notebook: `jupyter/volte2/volte_optimisation_test.ipynb`. Raw data in `jupyter/volte2/board_run_stride1/`:")
w("`results_optimisation.json`, `results_sensor_margin.json`, `results_blind.json`, `results_Lsweep.json`, the executed notebook and the plot.")
w("Ceiling test: `results/headroom_all.txt`.\n")
w("Every number below was measured on the board, on the on-chip virtual motor, with **all 432 faults per condition**")
w("(36 rotor angles × 3 speeds × 2 loads × drive/brake), unless marked otherwise. \"Cut\" is the mean reduction of the peak")
w("demagnetising current against shorting the motor at once. \"Worse\" counts faults where the engine ends higher than shorting.\n")

w("## Summary\n")
w("| | Result |\n|---|---|")
w("| Replay against the C++ engine | **%s bit-exact** |" % A["replay_bit_exact"])
w("| Engine latency | **%d cycles = %.2f µs** stuck ON, **%d cycles = %.2f µs** stuck OFF (budget 100 cycles) |"
  % (A["latency_on"], A["latency_on"] / 100, A["latency_off"], A["latency_off"] / 100))
w("| Stuck-ON cut | %.2f – %.2f %% in all 8 conditions |" % (mn([r["cut"] for r in R["top_on"]]), mx([r["cut"] for r in R["top_on"]])))
w("| Engine against the stored table | **%.2f – %.2f %% lower** (target 10 %%) |"
  % (mn([r["eng_vs_table"] for r in R["top_on"]]), mx([r["eng_vs_table"] for r in R["top_on"]])))
w("| Stuck-OFF cut | %.2f – %.2f %%, never worse than shorting |" % (mn([r["cut"] for r in R["top_off"]]), mx([r["cut"] for r in R["top_off"]])))
w("| Highest DC link under the engine | **870.0 V** in every stuck-ON and stuck-OFF run (limit 900 V); the table reaches %.1f V |"
  % mx([r["table_vmax"] for r in R["top_on"]]))
w("| Best reference controller found (ceiling) | %.2f – %.2f %%; the engine reaches %.1f – %.1f %% of it |"
  % (mn(C100.values()), mx(C100.values()), mn(ratio.values()), mx(ratio.values())))
w("| Timing | met; WNS **+0.512 ns** after the timing fix (was +0.042 ns) |\n")

w("## Test setup and definitions\n")
w("### Motor values (assumed, not real F1 data)\n")
w("| Quantity | Value | Note |\n|---|---|---|")
for row in [("Peak power", "350 kW", "limit used to set the full-load torque at each speed"),
            ("Speeds tested", "30,000 / 45,000 / 60,000 rpm", "electrical 2.0 / 3.0 / 4.0 kHz"),
            ("Pole pairs", "4", ""),
            ("Ld / Lq", "38 µH / 46 µH", "salient; q-axis saturates by up to 15 % at 1,500 A"),
            ("Magnet flux ψ", "0.024 Wb", "plus a 2 % 5th harmonic"),
            ("Phase resistance R", "5 mΩ", ""),
            ("DC link", "800 V, 150 µF", "battery contactor open after the fault (worst case)"),
            ("Diode / switch drop", "1.2 V", ""),
            ("Phase current limit", "750 A", "for the operating point before the fault"),
            ("Line back-EMF at 60,000 rpm", "1,045 V peak", "above 800 V, so turning everything off overcharges the DC link")]:
    w("| %s | %s | %s |" % row)
w("\nAll values are **assumed** for a plausible 350 kW, 60,000 rpm machine; they are not measured F1 data. The brief's first")
w("study used 60 µH, which cannot deliver 350 kW at 800 V, so L was lowered to 38–46 µH (see `docs/PROGRESS.md`). The engine")
w("predicts with a simpler, non-salient model: L = 38 µH, ψ = 0.024 Wb, R = 5 mΩ, C = 150 µF, unless it is given adapted values.\n")
w("### Fault cases\n")
w("432 faults per condition: 36 rotor angles (0°, 10°, …, 350°) × 3 speeds × 2 loads (50 %, 100 % of the torque limit) × drive or")
w("brake. The fault happens at t = 0 from the steady operating point. Conditions change the true motor (hot magnets ψ −10 %,")
w("L −20 %, both, a 10 mΩ extra resistance in phase C), the starting current (±250 A random) or the measured angle (±3° error).\n")
w("### What \"cut\" means\n")
w("- The harmful current is the **peak d-axis current in the magnet-weakening direction**, max(0, −i_d), not the peak phase current.")
w("- It is measured from the fault (t = 0) until max(101 µs + 1.25 electrical periods, 300 µs): **726 µs at 30,000 rpm,")
w("  518 µs at 45,000 rpm, 414 µs at 60,000 rpm**. This covers the engine's 100 µs, its handover to the permanent short, and the")
w("  short's own peak afterwards.")
w("- **Cut = mean over all faults of (peak with short now − peak with the method) / peak with short now.**")
w("- \"Worse\" counts faults where the method's peak is more than 0.01 % above shorting at once.")
w("- On the board the virtual motor runs in 0.1 µs float steps; the engine decides every 1 µs for 100 µs, then hands over to the short.\n")
w("### How the stored table was built\n")
w("- **Options:** a pattern is 4 segments of 5 µs (20 µs), each one of the 9 legal states of legs B and C, then the upper short:")
w("  9⁴ = 6,561 patterns. Every pattern was simulated for every fault of a separate training set (`model/oracle`).")
w("- **32 options** were picked greedily (`selectOptions`): start with \"short now\", then repeatedly add the pattern that lowers the")
w("  training-set peaks the most.")
w("- **Index:** speed (3 bins), load (2 bins), drive/brake (2) and measured rotor angle in **10° bins** (36): 432 cells. The training")
w("  set uses angles offset by 5° (5°, 15°, …), so the table never sees a test angle.")
w("- **Size:** 432 cells × 5 bits (which of the 32 options) + 32 option codes × 13 bits = **322 bytes** packed, 496 bytes byte-aligned.")
w("- **Why any table is limited:** even picking the best of all 6,561 patterns for each test fault afterwards gives only")
w("  12.94 % (see the best-fixed-pattern section). A table can only choose a pattern in advance; it cannot react to the flux.\n")
w("### Fixed-point formats in the engine\n")
w("| Signal | Type | Range | Resolution |\n|---|---|---|---|")
for row in [("Currents, DC-link voltage, scores J (`val_t`)", "ap_fixed<25,13>", "±4,096 A or V", "2⁻¹² = 0.24 mA / mV"),
            ("cos / sin of the angle (`coef_t`)", "ap_fixed<18,2>", "±2", "2⁻¹⁶ = 1.5 × 10⁻⁵"),
            ("Step gains h/L, hR/L, h/C (`gain_t`)", "ap_ufixed<18,-4>", "0 to 1/16", "2⁻²² = 2.4 × 10⁻⁷"),
            ("Squared current magnitude (`sq_t`)", "ap_ufixed<50,26>", "0 to 6.7 × 10⁷", "exact for val_t inputs"),
            ("State packet to the engine", "160 bits", "3 currents, cos, sin, Vdc, applied state", ""),
            ("Decision packet", "32 bits", "5-bit state + score", "")]:
    w("| %s | %s | %s | %s |" % row)
w("\nWhy this is enough: the largest current in any test is about 1,500 A, the largest DC-link voltage 909 V and the")
w("back-EMF amplitude the engine uses (ω·ψ) 603 V, all well inside")
w("±4,096; the resolution (0.24 mA) is 4,000 times finer than the 1 A hysteresis. Values are truncated exactly like the C++")
w("model, so the board engine is **bit-exact** with it (256/256 replay vectors), and the fixed-point engine matches the")
w("double-precision engine on 99.91 % of decisions with the same 23.37 % cut (HLS C simulation).\n")
w("### What `roll2` (the ceiling) is\n")
w("A reference controller with three advantages the engine does not have: it **knows the true detailed motor exactly**")
w("(saliency, saturation, diode drops), it **looks two decisions ahead** (all 9 × 9 = 81 two-period sequences), and it has")
w("**unlimited computing time**. For every sequence it simulates the real short afterwards until the peak has passed, so its")
w("score is exact. It uses the same 870 V limit and 1 µs decision period. It is the best reference controller found, not a proof of the best possible.\n")

w("## Hardware\n")
w("| | First build | Timing-fixed build |\n|---|---|---|")
for a, b, c in [("WNS (setup)", "+0.042 ns", "**+0.512 ns**"), ("WHS (hold)", "+0.007 ns", "+0.051 ns"),
                ("Failing endpoints", "0 of 65,551", "0 of 65,598"),
                ("LUTs", "28,165 / 53,200 (52.9 %)", "28,180 (53.0 %)"), ("Registers", "30,229 / 106,400 (28.4 %)", "30,253 (28.4 %)"),
                ("DSP48", "155 / 220 (70.5 %)", "155 (70.5 %)"), ("BRAM", "0.5 / 140 (0.4 %)", "0.5 (0.4 %)")]:
    w("| %s | %s | %s |" % (a, b, c))
w("\nBoth builds have the same address map, 64 KB each: `volte_vmotor_0` 0x4000_0000, `volte_engine_axis_0` 0x4001_0000,")
w("`axi_gpio_0` (latency readout) 0x4120_0000, `axi_gpio_1` (clear) 0x4121_0000. AXI-Lite register slices sit in front of both HLS cores.")
w("Vivado reports SMARTCONNECT-2 warnings for the slices; they are advisory only.\n")
w("**Timing fix.** The worst path was in the virtual motor: a float compare (`fcmp`) feeding `resolve` → `dik` and fanning out")
w("to 32–39 loads into the clock enable of a 32-bit register (10 logic levels, 69 % of the delay in routing). Post-route physical")
w("optimisation alone changes nothing, because the path does not fail. Re-placing and re-routing with 0.5 ns of extra setup")
w("uncertainty (ExtraTimingOpt placement, AggressiveExplore phys_opt and routing), then removing it, gives WNS +0.512 ns with no")
w("RTL or HLS change. The new worst path is a carry chain in the engine's candidate pipeline. On the board the new bitstream is")
w("256/256 bit-exact, has the same latency and gives engine peaks identical to the first build. Files: `vivado/timing_fix/`.\n")

w("## 2. Top switch stuck ON, against the stored table\n")
w("| Condition | Engine cut | Table cut | **Engine below table** | Worse (max) | Engine Vmax | Table Vmax | Table > 900 V |")
w("|---|---|---|---|---|---|---|---|")
for c in conds:
    r = ON[c]
    w("| %s | %.2f %% | %.2f %% | **%.2f %%** | %d (%.2f %%) | %.1f V | %.1f V | %d |"
      % (c, r["cut"], r["table_cut"], r["eng_vs_table"], r["worse"], r["max_worse"], r["vmax"], r["table_vmax"], r["table_over_900"]))
w("\nThe table is the 32-option stored table: 32 fixed 4 × 5 µs patterns, one looked up per fault. The engine beats it by more than 10 % in every")
w("condition. In `unusual_currents` the table breaks the 900 V limit in 4 faults; the engine never goes above 870 V.")
w("`angle_error_3deg` and `combined` apply each fault's real rotor-angle error to what the engine measures.\n")

w("## Cut against rotor angle\n")
w("![Cut against rotor angle](img/board_cut_vs_angle.png)\n")
w("Left: mean cut against the rotor angle at the fault, nominal motor, all 12 faults per angle. Right: mean cut per condition.")
w("The result depends strongly on the angle. For a stuck-ON switch the weakest angles are around 0° and 350°, where the")
w("cut is only about 5 %: shorting at once is already close to the best action there. The best angles, 170–180°, reach about")
w("43 %. The 23 % average hides this spread. For a stuck-OFF switch the pattern is reversed: weakest around 120° (about 25 %),")
w("strongest near 250–310° (about 45 %).\n")

w("## Safety margin\n")
w("**Rule:** the engine leaves the short only if the best other state's score J beats the short's score J(short) by more than")
w("max(1 A, J(short) / 2⁹). J(short) / 2⁹ = J(short) / 512 = **0.195 %** of the short's predicted peak, done in hardware as a 9-bit right")
w("shift (`relsh = 9`). Where earlier notes say \"0.2 %\" they mean this same setting, rounded. Without the margin only the 1 A")
w("hysteresis applies.\n")
w("| Condition | Cut, no margin | Worse (max) | **Cut, margin** | **Worse (max)** |\n|---|---|---|---|---|")
for c in conds:
    w("| %s | %.2f %% | %d (%.2f %%) | %.2f %% | %d (%.2f %%) |"
      % (c, ON[c]["cut"], ON[c]["worse"], ON[c]["max_worse"], ONM[c]["cut"], ONM[c]["worse"], ONM[c]["max_worse"]))
w("\nTotal worse faults fall from %d to %d of 3,456, and the worst case from %.2f %% to %.2f %%, for at most %.2f points of cut.\n"
  % (sum(ON[c]["worse"] for c in conds), sum(ONM[c]["worse"] for c in conds), mx([ON[c]["max_worse"] for c in conds]),
     mx([ONM[c]["max_worse"] for c in conds]), mx([ON[c]["cut"] - ONM[c]["cut"] for c in conds])))

w("## 4. Top switch stuck OFF (18 states, lower short)\n")
w("| Condition | Cut | Worse | Vmax | Latency |\n|---|---|---|---|---|")
for c in conds:
    r = OFF[c]
    w("| %s | %.2f %% | %d | %.1f V | %d cycles |" % (c, r["cut"], r["worse"], r["vmax"], r["lat_max"]))
w("\nThe engine is never worse than shorting for this fault.\n")

w("## Phase-B current sensor fault (+20 % gain, +40 A offset)\n")
w("**Detection and reconstruction:** the engine is **not told** that the sensor is faulty. Every 1 µs the measurement path checks")
w("that the three phase currents add up to zero (the motor has no neutral connection). If |i_a + i_b + i_c| > 20 A, i_b is rebuilt as")
w("−(i_a + i_c) before the engine sees it. The rebuild assumes the faulty sensor is phase B; finding *which* phase is faulty is not")
w("implemented. In this test the check sits in the virtual motor's measurement model, which stands for the drive's current-sensing")
w("layer. The stuck switch itself is assumed to be detected by the drive; the engine is started with the fault type set.\n")
w("| Condition | Reconstructed | **Reconstructed + margin** | Raw | Raw + margin |\n|---|---|---|---|---|")
for c in conds:
    w("| %s | %s | **%s** | %s, %.1f V | %s, %.1f V |" % (c, f(SR[c]), f(SRM[c]), f(RAW[c]), RAW[c]["vmax"], f(RAWM[c]), RAWM[c]["vmax"]))
w("\n| Totals over 3,456 faults | Worse | Max worse | Vmax |\n|---|---|---|---|")
for n, D in [("Reconstructed", SR), ("**Reconstructed + margin**", SRM), ("Raw", RAW), ("Raw + margin", RAWM)]:
    w("| %s | %d | %.2f %% | %.1f V |" % (n, sum(D[c]["worse"] for c in conds), mx([D[c]["max_worse"] for c in conds]), mx([D[c]["vmax"] for c in conds])))
w("\nWith reconstruction, the margin removes two thirds of the worse faults and brings the worst case under 0.6 %: this is the")
w("configuration to use. Without reconstruction, the faulty reading misleads the engine's own prediction, so the margin cannot")
w("help; the worst case reaches 7.5 % and the DC link 872 V (still under 900 V). Reconstruction is required.\n")

w("## 6. Sensor noise and fault-detection delay (nominal, stuck ON)\n")
w("| Detection delay | Noise | Cut | Worse | Reaction | Reaction + engine |\n|---|---|---|---|---|---|")
for x in A["noise_delay"]:
    w("| %d µs | %.0f A | %.2f %% | %d | %.1f µs | %.2f µs |" % (x["ndet"], x["noise"], x["cut"], x["worse"], x["reaction_us"], x["reaction_us"] + x["lat"] / 100))
w("\nUp to 5 µs of detection delay and 5 A of current noise cost at most 0.3 points of cut.\n")

w("## 7. Engine not told the motor values\n")
w("In four conditions the engine normally receives adapted motor values (an ARM estimate with 5 % error). Here it keeps the")
w("nominal L = 38 µH and ψ = 0.024 Wb. The other four conditions use the nominal motor, so they are unaffected.\n")
w("| Condition | Told (adapted) | **Not told** | Not told + margin |\n|---|---|---|---|")
for c in bl:
    w("| %s | %s | **%s** | %s |" % (c, f(ON[c]), f(bl[c]), f(blm[c])))
w("\n- A magnet change (hot magnets) costs about 1.2 points but stays within every target.")
w("- A 20 %% inductance drop is the limit: the cut falls to %.2f %% (below the 20 %% minimum) and the worst case to %.2f %% (over the 2 %% limit); the margin brings it only to %.2f %%."
  % (bl["L_minus20"]["cut"], bl["L_minus20"]["max_worse"], blm["L_minus20"]["max_worse"]))
w("- `combined` does not change: inductance and magnet flux are both about 10 % low, so ψ/L, which sets the predicted short-circuit current, stays the same.")
w("- The DC link stays at 870 V in every run.\n")
w("### Inductance sweep, engine not told (nominal motor, all 432 faults per point)\n")
w("| True L change | Cut | Worse (max) | With margin: worse (max) | Engine told the true L |\n|---|---|---|---|---|")
lb = LS["Lsweep_blind"]; lm = LS["Lsweep_blind_m"]; lt = LS["Lsweep_told"]
for a, b, c in zip(lb, lm, lt):
    ok = a["cut"] >= 20 and a["max_worse"] <= 2
    w("| %s | %.2f %%%s | %d (%.2f %%) | %d (%.2f %%) | %.2f %%, max %.2f %% |" % (a["cond"].replace("L ", "").replace("+0 %", "0 %"), a["cut"], "" if ok else " ❌",
      a["worse"], a["max_worse"], b["worse"], b["max_worse"], c["cut"], c["max_worse"]))
w("\nWhen the engine is told the true inductance, the cut stays at 23.3 % at every point. Not told, the cut falls by about")
w("0.85 points per 5 % of inductance error. Down to −15 % every minimum target still holds (cut ≥ 20 %, never more than 2 % worse; with the")
w("margin the worst case is 0.96 %). At −20 % the cut drops below 20 % and the worst case exceeds 2 %.")
w("**So the engine needs the inductance to within about 15 %.** The design provides this through AXI-Lite updates from the ARM.\n")

w("## 8. Ceiling test: the best reference controller found\n")
w("`model/headroom` runs reference controllers that know the true motor exactly and have no time limit. The strongest, `roll2`,")
w("tries every two-period sequence of the 9 states, then simulates the real short until the peak has passed.\n")
w("| Condition | Ceiling, 100 µs | Ceiling, 250 µs | Engine (board) | Engine / ceiling |\n|---|---|---|---|---|")
for c in conds:
    w("| %s | %.2f %% | %s | %.2f %% | %.1f %% |" % (c, C100[c], ("%.2f %%" % C250[c]) if c in C250 else "running", ON[c]["cut"], ratio[c]))
w("\n**No controller tested reaches 25 %% in any condition.** The ceiling is %.2f – %.2f %%. For nominal, a 250 µs window adds only %.2f points"
  % (mn(C100.values()), mx(C100.values()), C250["nominal"] - C100["nominal"]))
w("(%.2f %%); the 250 µs pass for the other conditions was still running when this was written. The engine reaches %.1f – %.1f %% of the ceiling; the largest gap is `hot_magnets` (%.1f points)."
  % (C250["nominal"], mn(ratio.values()), mx(ratio.values()), C100["hot_magnets"] - ON["hot_magnets"]["cut"]))
w("The `engine` rows inside `headroom_all.txt` use nominal motor values and no angle error, so compare the ceiling with the board column above.\n")

w("## 9. Why the brief's 25 % does not carry over: the best fixed pattern\n")
w("All 6,561 fixed 4 × 5 µs patterns, with the best one picked for each fault afterwards (more than any table can do), from the")
w("stored oracle matrices `results/oracle_<condition>_test.bin`:\n")
w("| Best fixed pattern per fault | nominal | unusual_currents |\n|---|---|---|")
w("| stays ≤ 870 V | 12.85 % | 12.88 % |\n| stays ≤ 900 V | 12.94 % | 13.01 % |\n| no voltage limit | 12.94 % | 13.04 % |")
w("\nThe voltage limit is not what holds fixed patterns back. A pattern decided in advance cannot follow the stator flux after")
w("the fault, so it stops at about 13 %, and the 32-option table already gets 12.7 % of that. The brief's first study found 25 %")
w("with fixed patterns on its own simpler motor (60 µH, assumed values that cannot deliver 350 kW, see `docs/PROGRESS.md`). On the")
w("corrected, detailed motor the same kind of patterns gives 12.9 %, and no controller reaches 25 %. The brief's 25 % \"excellent\"")
w("figure was set on that first motor, so it is not a reachable target here; the meaningful measure is the share of the ceiling.\n")

w("## 10. Targets from the project brief\n")
w("| Measure | Minimum | Excellent | **Achieved on the board** | |\n|---|---|---|---|---|")
rows = [
    ("Average cut in harmful current", "20 %", "25 %",
     "%.1f – %.1f %% (ceiling %.1f – %.1f %%)" % (mn([r["cut"] for r in R["top_on"]]), mx([r["cut"] for r in R["top_on"]]), mn(C100.values()), mx(C100.values())),
     "minimum ✅ (excellent not physically reachable)"),
    ("Harmful current against the stored table", "equal", "10 % lower",
     "**%.1f – %.1f %% lower**" % (mn([r["eng_vs_table"] for r in R["top_on"]]), mx([r["eng_vs_table"] for r in R["top_on"]])), "excellent ✅"),
    ("Decision time", "20 µs", "10 µs", "**%.2f µs** stuck ON, %.2f µs stuck OFF" % (A["latency_on"] / 100, A["latency_off"] / 100), "excellent ✅"),
    ("Compared with \"short now\"", "never > 2 % worse", "never worse",
     "max %.2f %% (with margin %.2f %%); stuck OFF never worse" % (mx([ON[c]["max_worse"] for c in conds]), mx([ONM[c]["max_worse"] for c in conds])),
     "minimum ✅"),
    ("Highest DC-link voltage (800 V system)", "900 V", "900 V", "870.0 V", "excellent ✅"),
    ("Fault types handled", "1", "3", "3: top stuck ON, top stuck OFF, phase-B sensor", "excellent ✅"),
    ("Board use at 100 MHz", "fits, timing met", "< 80 % DSP and BRAM", "70.5 % DSP, 0.4 % BRAM, WNS +0.512 ns", "excellent ✅"),
]
for r in rows:
    w("| %s | %s | %s | %s | %s |" % r)
w("\n\"Choices within 5 % of the best\" (99.5 – 100 %) and \"virtual motor error against the reference\" (0.52 %) were measured")
w("in the earlier board run (`results/board_results.md`) and were not re-measured on this build.\n")

w("## How to reproduce\n")
w("Repository: `https://github.com/Adeeb-ali/Voltage_Optimization_and_Low_latency_Transient_Emergency_eXecution` (branch `main`).\n")
w("| Tool | Version |\n|---|---|")
for row in [("Vivado / Vitis HLS", "2026.1"), ("Board image", "PYNQ 2.5 (Glasgow), Python 3.6.5"), ("Board", "PYNQ-Z2, xc7z020clg400-1, FCLK0 = 100 MHz"),
            ("Host compiler (model)", "g++ 11.4, C++17, OpenMP"), ("Host OS", "Ubuntu 22.04")]:
    w("| %s | %s |" % row)
w("\n```")
w("# 1. reference model, oracle and ceiling (host)")
w("cd model && make && make results          # oracle: about 6.5 min per condition")
w("ONLY=roll2 ./headroom 100 nominal hot_magnets L_minus20 hot_and_L unusual_currents angle_error_3deg unbalanced combined")
w("")
w("# 2. HLS cores (host, Vitis 2026.1 on PATH)")
w("cd hls && ./run.sh engine_axis csim && ./run.sh engine_axis synth && ./run.sh engine_axis package")
w("          ./run.sh vmotor csim      && ./run.sh vmotor synth      && ./run.sh vmotor package")
w("")
w("# 3. bitstream (host)")
w("cd vivado && vivado -mode batch -source scripts/build.tcl")
w("#    timing fix (re-place / re-route with 0.5 ns extra margin):")
w("#    vivado -mode batch -source timing_fix/overconstrain.tcl -tclargs build/volte.runs/impl_1")
w("")
w("# 4. board")
w("scp -r jupyter/volte2 xilinx@<board-ip>:~/jupyter_notebooks/")
w("#    open volte2/volte_optimisation_test.ipynb in Jupyter (port 9090), Run All: about 45 min with STRIDE = 1")
w("")
w("# 5. this report and the terminal summary")
w("python3 results/make_board_results.py .  &&  python3 results/show_results.py")
w("```\n")
w("**Board notes.**")
w("- PYNQ 2.5 runs **Python 3.6**: `math.remainder` (3.7+) is not available; the notebook uses `x − 2π·round(x/2π)` instead.")
w("- PYNQ 2.5 does not set FCLK0 from the `.hwh`; the driver sets 100 MHz after loading the overlay.")
w("- Loading an overlay needs root: run the notebook from Jupyter (which runs as root) or with `sudo`.")
w("- `volte.bit` and `volte.hwh` must have the same base name and sit next to the notebook.\n")

w("## Notebook fixes made during this run\n")
w("- `math.remainder` does not exist in the board's Python 3.6 (PYNQ 2.5): replaced by `x - 2π·round(x/2π)`, identical results.")
w("- The noise-table loop overwrote the replay `lat` variable, so saving failed: loop variable renamed.")
w("- A `%` inside a printed title broke `%`-formatting in the sensor-margin cell: escaped.")
w("- Added to `jupyter/volte/` and `jupyter/volte2/`: the stored-table comparison in the stuck-ON sweep, `STRIDE = 1`,")
w("  the sensor-margin test and the not-told test.")

txt = "\n".join(L) + "\n"
n = [0]
def _num(m):
    if m.group(1).startswith("Summary"): return m.group(0)
    n[0] += 1; return "## %d. %s" % (n[0], m.group(1))
txt = re.sub(r"^## (?:\d+\. )?(.+)$", _num, txt, flags=re.M)
open("results/board_results_optimisation.md", "w").write(txt)
print("written %d lines; 250 us ceiling done for: %s" % (len(L), list(C250)))
