#!/usr/bin/env python3
"""Writes presets/*.json. Pin angles follow the engine's convention
(TDC when crank angle = rot·(bore axis − pin); bank 0 axis = +bankAngle/2).
The presets have been edited by hand since (fuel systems, gearboxes, superchargers): running this again LOSES that. For making new ones."""
import json, os

def pipe(l, d): return {"length": l, "diameter": d}
# (3rd to 5th from drag-strip runs of the race car, 5th geared for 130 mph at the limiter: DESIGN 16.13)
HATCH = {"gearRatios": [3.6, 2.1, 1.56, 1.23, 0.98], "finalDrive": 4.1, "wheelRadius": 0.31,
         "mass": 1250, "cdA": 0.65, "rollCoeff": 0.012, "brakeTorqueMax": 3000}
SPORTS = {"gearRatios": [3.2, 2.1, 1.5, 1.2, 1.0, 0.85], "finalDrive": 3.7, "wheelRadius": 0.33,
          "mass": 1500, "cdA": 0.62, "rollCoeff": 0.012, "brakeTorqueMax": 4000}
# the shared six-speed box fitted to each car's power (drag-strip runs and laps: DESIGN 16.13)
SALOON = {**SPORTS, "finalDrive": 4.4}
TALL_TOP = {**SPORTS, "gearRatios": [3.2, 2.1, 1.5, 1.2, 1.0, 0.8]}
TRUCK = {**SPORTS, "gearRatios": [3.1, 2.3, 1.75, 1.37, 1.08]}
GT = {**SPORTS, "gearRatios": [2.8, 2.05, 1.58, 1.29, 1.07, 0.9]}
BIKE = {"gearRatios": [2.8, 2.0, 1.6, 1.3, 1.1], "finalDrive": 6.0, "wheelRadius": 0.32,
        "mass": 320, "cdA": 0.5, "rollCoeff": 0.015, "brakeTorqueMax": 1200}
# Big cruiser twin: six speeds, primary x final ~3.3, so ~11:1 overall in 1st, 3.3:1 in 6th
CRUISER = {"gearRatios": [3.34, 2.31, 1.72, 1.39, 1.18, 1.00], "finalDrive": 3.29, "wheelRadius": 0.32,
           "mass": 400, "cdA": 0.6, "rollCoeff": 0.015, "brakeTorqueMax": 1400}

def ex(headers, collector="all_into_one", crossover="none", outlets=1, muffler="chambered",
       mid=pipe(1.6, 0.05), tail=pipe(0.5, 0.05), sec=pipe(0.35, 0.048), cat=True, resonator=True,
       vol=0.018, mlen=0.45, cross=pipe(0.25, 0.05)):
    return {"headers": headers, "collector": collector, "crossover": crossover, "secondary": sec,
            "midPipe": mid, "crossPipe": cross, "cat": cat, "catBody": pipe(0.15, 0.11),
            "resonator": resonator, "muffler": muffler, "mufflerVolume": vol, "mufflerLength": mlen,
            "outlets": outlets, "tailpipe": tail}

def eng(layout, pins, order, bank, bore, stroke, rod, cr, redline, idle, inertia, bank_angle=0,
        evo=130, evc=370, ivo=350, ivc=590):
    return {"layout": layout, "cylinders": len(pins), "bankAngleDeg": bank_angle,
            "crankPinDeg": pins, "firingOrder": order, "bank": bank, "bore": bore, "stroke": stroke,
            "conRod": rod, "compressionRatio": cr,
            "valves": {"evo": evo, "evc": evc, "ivo": ivo, "ivc": ivc},
            "redlineRpm": redline, "idleRpm": idle, "inertia": inertia}

def v_pins(n, bank_angle, interval):
    """Even-firing V with cylinders alternating banks and firing in number order:
    pin = axis − interval·k (mod 360)."""
    pins, bank = [], []
    for k in range(n):
        b = k % 2
        axis = bank_angle / 2 if b == 0 else -bank_angle / 2
        pins.append(round((axis - interval * k) % 360, 3)); bank.append(b)
    return pins, list(range(1, n + 1)), bank

P = {}
P["i4_na"] = dict(name="Inline-4, naturally aspirated",
    engine=eng("inline", [0, 180, 180, 0], [1, 3, 4, 2], [0] * 4, 0.086, 0.086, 0.145, 10.5, 7000, 850, 0.15),
    exhaust=ex([pipe(0.40, 0.040)] * 4, "four_two_one"), car=HATCH)
P["flat4_turbo_unequal"] = dict(name="Flat-4 turbo, unequal headers",
    engine=eng("flat", [0, 180, 180, 0], [1, 3, 2, 4], [0, 1, 0, 1], 0.0995, 0.079, 0.130, 8.2, 6800, 800, 0.17, 180),
    exhaust=ex([pipe(0.45, 0.040), pipe(0.80, 0.040), pipe(0.45, 0.040), pipe(0.80, 0.040)],
               muffler="turbo", mid=pipe(1.5, 0.063), tail=pipe(0.4, 0.063), resonator=False),
    car=TALL_TOP, turbo={"fitted": True, "compressorDiameter": 0.052, "turbineAR": 0.63,
                       "mainBlades": 6, "splitterBlades": 6, "wastegateBoostPa": 100000, "blowOffValve": True})
P["i6"] = dict(name="Inline-6",
    engine=eng("inline", [0, 120, 240, 240, 120, 0], [1, 5, 3, 6, 2, 4], [0] * 6, 0.084, 0.089, 0.135, 10.2, 7000, 750, 0.2),
    exhaust=ex([pipe(0.55, 0.040)] * 6, mid=pipe(1.6, 0.06), tail=pipe(0.5, 0.06)), car=SALOON)
pins, order, bank = v_pins(6, 60, 120)
P["v6_60"] = dict(name="V6 60°, dual exhaust",
    engine=eng("v", pins, order, bank, 0.093, 0.0858, 0.150, 10.5, 6800, 750, 0.2, 60),
    exhaust=ex([pipe(0.50, 0.040)] * 6, "per_bank", outlets=2, mid=pipe(1.4, 0.055), tail=pipe(0.5, 0.055)),
    car=SPORTS)
V8X_ENGINE = eng("v", [0, 0, 90, 90, 270, 270, 180, 180], [1, 8, 4, 3, 6, 5, 7, 2], [0, 1] * 4,
                 0.1016, 0.0924, 0.155, 10.4, 6500, 700, 0.3, 90)
# Stock cast log manifolds: each bank's runners lengthen toward the outlet end, so
# every cylinder's pulse arrives differently. That cylinder-to-cylinder difference
# is what keeps the cross-plane's uneven per-bank firing audible (the burble).
V8X_LOG = {1: 0.95, 3: 0.75, 5: 0.55, 7: 0.35, 2: 0.35, 4: 0.55, 6: 0.75, 8: 0.95}
P["v8_crossplane"] = dict(name="V8 cross-plane, log manifolds, dual + H-pipe",
    engine=V8X_ENGINE,
    exhaust=ex([pipe(V8X_LOG[c], 0.044) for c in range(1, 9)], "per_bank", "h_pipe", 2, mid=pipe(1.4, 0.063),
               tail=pipe(0.6, 0.063), sec=pipe(0.4, 0.063), vol=0.012), car=TALL_TOP)
P["v8_crossplane_tube_headers"] = dict(name="V8 cross-plane, equal-length tube headers, dual + H-pipe",
    engine=V8X_ENGINE,
    exhaust=ex([pipe(0.75, 0.044)] * 8, "per_bank", "h_pipe", 2, mid=pipe(1.4, 0.063),
               tail=pipe(0.6, 0.063), sec=pipe(0.4, 0.063), vol=0.012), car=TRUCK)
P["v8_flatplane"] = dict(name="V8 flat-plane, dual + X-pipe",
    engine=eng("v", [0, 180, 180, 0, 0, 180, 180, 0], [1, 5, 3, 7, 4, 8, 2, 6], [0] * 4 + [1] * 4,
               0.094, 0.081, 0.140, 12.0, 9000, 900, 0.2, 90,
               evo=123, evc=377, ivo=344, ivc=582),  # F355 figures, second hand (DESIGN §6.1)
    exhaust=ex([pipe(0.45, 0.042)] * 8, "per_bank", "x_pipe", 2, "straight_through", mid=pipe(1.2, 0.06),
               tail=pipe(0.4, 0.06), sec=pipe(0.3, 0.06), resonator=False), car=SPORTS)
pins, order, bank = v_pins(12, 60, 60)
P["v12"] = dict(name="V12 60°, dual exhaust",
    engine=eng("v", pins, order, bank, 0.089, 0.0804, 0.140, 11.8, 8500, 900, 0.35, 60),
    exhaust=ex([pipe(0.60, 0.040)] * 12, "per_bank", outlets=2, muffler="straight_through",
               mid=pipe(1.4, 0.063), tail=pipe(0.6, 0.063), sec=pipe(0.4, 0.063)), car=GT)
P["single"] = dict(name="Single cylinder",
    engine=eng("single", [0], [1], [0], 0.100, 0.080, 0.150, 11.0, 8000, 1200, 0.05),
    exhaust=ex([pipe(0.90, 0.045)], muffler="straight_through", mid=pipe(0.3, 0.045), cat=False, resonator=False),
    car=BIKE)
P["vtwin"] = dict(name="V-twin 45°",
    engine=eng("v", [0, 0], [1, 2], [0, 1], 0.1016, 0.1143, 0.190, 9.5, 5500, 900, 0.12, 45),
    exhaust=ex([pipe(0.70, 0.045), pipe(0.95, 0.045)], muffler="straight_through", mid=pipe(0.4, 0.05),
               cat=False, resonator=False), car=CRUISER)

out = os.path.join(os.path.dirname(__file__), "..", "presets")
os.makedirs(out, exist_ok=True)
for k, v in P.items():
    v.setdefault("combustion", {"covIdle": 0.08, "covLoad": 0.02, "afterfire": False, "richness": 0.5, "noise": 1.0, "seed": 1})
    v.setdefault("turbo", {"fitted": False})
    with open(os.path.join(out, k + ".json"), "w") as f:
        json.dump(v, f, indent=2)
print("wrote", len(P), "presets")
