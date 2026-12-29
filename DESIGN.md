# chalkwalk-enginesound -- Design

> Sections carry stable numbers, cited in the source as `DESIGN §N`; they are those of the
> game the library was written in, so some are missing here. Choices marked **[call]** or
> **[builder]** were made while building. "The race" is that game, and paths that begin
> with `race/` are in it. Goals are in `GOALS.md`.

## 1. Intent

The question is whether a car engine sound **built from its geometry** can be
both diverse and plausible (G1, G2). The model has three parts:

- a combustion event per cylinder, timed by crank geometry and shaped by load
- sources for the other noise-making parts of the car
- a coupled network of pipes, chambers and casings that those sources excite

One vehicle simulation drives it all. The project starts as accurately as is
practical, then measures which parts can be replaced by cheap stand-ins (G6).

The deliverable is an instrument for building, hearing, comparing and costing engine
sounds, and a library that a game can use.

## 2. Approaches considered

| | Approach | Verdict |
|---|---|---|
| A | Single HTML file; all DSP hand-written in JS in an AudioWorklet | Viable, simplest to share. Superseded by C |
| B | Single HTML file; Web Audio's built-in Delay/Biquad nodes wired into loops | Rejected. A feedback loop through Web Audio carries at least 128 samples (~2.7 ms) of delay, longer than a header pipe's round trip, so pipes can't be tuned and junctions can't be coupled. Fails "accurate first" |
| C | **C++ engine library + SDL3/OpenGL front end, built natively and to WebAssembly** | **Chosen by the owner.** Faster DSP for the accurate tier, honest CPU measurement (G9), a native app, reuse of C++ code, and a path into a game engine later. Costs a build step |
| D | Offline render in Python | Rejected as the product (not drivable). Kept as the analysis side (§11) |

## 3. Architecture

```
 input (keys / gamepad / UI)
        │  control snapshot (lock-free)
        ▼
 ┌──────────── audio thread ───────────────────────────────┐
 │ vehicle sim ─► engine state (crank θ, ω, load, gear,    │
 │  (§4)          shaft speeds, boost, turbo ω)            │
 │                    │                                    │
 │      ┌─────────────┼─────────────┬─────────┬────────┐   │
 │      ▼             ▼             ▼         ▼        ▼   │
 │  combustion     intake        turbo     block   driveline   layers (§6)
 │      │             │             │         │        │   │
 │      └──── injection points into the network (§5) ──┘   │
 │                    ▼                                    │
 │      radiators: tailpipe(s), intake mouth, block, box   │
 │                    ▼                                    │
 │      listener mix (§7) ─► output                        │
 └─────────────────────────────────────────────────────────┘
        │  meters, analysis frames, per-layer CPU (lock-free)
        ▼
 UI thread: controls, spectrogram, layer mixer, editors
```

- **`engine_core`** is a plain C++17 static library with no SDL, no files and
  no UI. It holds the vehicle sim, engine geometry, layers, network and
  listener. It is real-time safe: no allocation, locks or I/O in `process()`.
  Rebuilding the network when the specification changes happens off the audio
  thread, followed by an atomic swap with a short crossfade.
- **`app`** is the SDL3 + OpenGL ES 3 (WebGL2 in the browser) front end.
  **[call]** Dear ImGui for the controls and editors: it is quick to build, and
  it works in both builds.
- **`render`** is a native command-line tool. It runs a scripted drive
  (time-stamped throttle/brake/gear, or a forced rpm/load trajectory) through
  `engine_core` and writes a WAV, an engine-state CSV and a per-layer CPU report.
  It is used for tests, for comparisons and for cost measurement (G6, G9).
- **Real-time target.** The accurate tier must run live, or close to it, on the
  development machine (Ryzen 9 5900HX), natively, for every preset. It may use
  several cores. Threads may split work that is not inside one coupled loop:
  per-layer sources, modal bodies, the listener, analysis. They must not add
  block latency inside a coupled acoustic loop **[builder]**: how to partition
  the network, if at all. The browser build may fall short on the largest
  presets; the cheap tier is what must run live everywhere.
- **Simulation rate.** The vehicle sim integrates per sample, or in sub-blocks
  of ≤32 samples with crank angle interpolated per sample **[builder]**, so
  firing events are timed to the sample. Sample rate is 48 kHz; the network may
  run oversampled if tuning accuracy needs it **[builder]**.

## 4. Vehicle and engine simulation

### 4.1 Engine specification

| Field | Notes |
|---|---|
| Layout | inline, V (bank angle), flat/boxer, single, V-twin |
| Cylinders, firing order | Presets supply them; editable |
| Crank | crank-pin angles, so cross-plane vs flat-plane V8, odd-fire V6, big-bang I4 fall out of the geometry. **Firing angles are computed** from layout + crank + firing order, never typed directly |
| Bore, stroke, compression ratio | Displacement → torque scale and pulse energy. Stroke → mean piston speed → default redline |
| Valve timing | Exhaust valve open/close (EVO/EVC) and intake open/close (IVO/IVC) in crank degrees. Sets when pulses happen and how long each valve acts |
| Redline, limiter type | fuel-cut limiter (audible stutter) |
| Idle rpm | idle controller target |
| Flywheel/rotating inertia | rev rate in neutral |

### 4.2 Torque and load

- **Torque at full throttle.** Mean effective pressure × displacement, shaped
  by a torque curve over rpm.
  - **[call]** The default curve is generated from displacement and valve
    timing. The editor allows override.
- **Throttle maps to manifold pressure** (or boost, §6.3), and manifold
  pressure maps to trapped charge per cycle. Trapped charge sets combustion
  energy, so it sets both torque and pulse amplitude. This is the single "load"
  quantity every layer reads.
- **Losses.**
  - Friction rises with rpm.
  - Pumping loss is large at closed throttle, so closing the throttle gives
    engine braking.
  - Fuel cut on overrun above a threshold rpm.

### 4.3 Driveline and car

- **Clutch:** a slip model, with torque capacity set by the pedal.
- **Gearbox:** gear ratios and a final drive. Shaft speeds are exported for
  the driveline layer (§6.5).
- **Car:** wheel radius, mass, rolling resistance, aerodynamic drag, and brakes.
- **Presets:** a few sensible cars to pair with the engine presets.
  - **[call]** Car data is invented but realistic: masses, gearing and torque
    in normal ranges. The vehicle sim only has to produce plausible engine
    states.
  - Matching a reference recording doesn't depend on the car data. Forced mode
    (§4.4) drives rpm and load directly from the inferred curve.

### 4.4 Controls

| Input | Control |
|---|---|
| Keyboard | throttle and brake (progressive with hold), clutch, shift up/down, neutral |
| Gamepad | analogue triggers via SDL3; works in both builds |
| UI | sliders for all of the above |

**Forced mode** replaces the vehicle sim with direct rpm and load sliders, for
matching a reference state (§11).

## 5. The resonator network

### 5.1 Elements

All acoustic elements are 1D. **[call]** The variables are pressure /
volume-velocity travelling waves on digital waveguides, with scattering
junctions. Passivity is structural, and the elements map directly onto exhaust
acoustics.

| Element | Model |
|---|---|
| Pipe segment | Bidirectional waveguide. Fractional-delay length (Thiran allpass or Lagrange **[builder]**). Impedance from cross-section area. A loss filter for wall friction and heat. Sound speed from gas temperature (§5.3) |
| Junction (N-port) | Pressure-continuity scattering, weighted by area. Covers area steps, Y-collectors, 4-1 and 4-2-1 collectors, H-pipe and X-pipe crossovers |
| Expansion chamber | Two area steps around a short wide section; also a lumped volume where the chamber is small compared with a wavelength |
| Helmholtz side branch | Lumped resonator (neck + volume) on a junction port, for resonators and airboxes |
| Perforated / absorptive section | Lossy segment with frequency-dependent attenuation (muffler packing, catalytic converter) |
| Valve termination | Time-varying reflection at the cylinder end of each runner: rigid when closed, absorbing into the cylinder volume when open, following the valve lift curve |
| Open end / radiator | Frequency-dependent reflection (low frequencies reflect, high frequencies radiate) and an output tap carrying radiated pressure (the derivative of volume velocity at the mouth) |
| Restriction | Variable lossy junction, for the throttle plate, the turbine and the wastegate |
| Modal body | A small bank of modes driven by force, for structure-borne paths (engine block, gearbox casing). A separate kind of element; it couples to the air network only through its radiator, not by scattering |

### 5.2 Exhaust specification

- **Headers:** per-cylinder length and diameter. Equal versus unequal lengths is
  a first-class option, because unequal headers make the boxer rumble.
- **Collector:** topology (4-1, 4-2-1, per-bank).
- **Crossover:** H-pipe or X-pipe, for V engines.
- **Catalytic converter.**
- **Mid-pipe.**
- **Resonator:** optional.
- **Muffler:** type (straight-through absorptive, chambered, turbo-style).
- **Outlets:** tailpipe length and diameter; single or dual outlets.

### 5.3 Temperature

- **Gas temperature controls pitch.** It sets sound speed (c ≈ 20.05·√T m/s),
  so it sets every pipe's resonances.
- **Temperature follows speed and load** as measured in a manifold: US patent
  5,303,168 (Ford), Fig. 1A, 14.6:1, MBT spark, read off the plot (`ExhaustHeat.h`):
  ~590 K at 1000 rpm and 0.15 load, ~870 K at 3000, ~1180 K at 5000 rpm and 0.85
  load. Its "aircharge" is taken as our load (its unit is not given); beyond the plot it
  is held constant. The turbine sees the same gas. It falls along the system to 0.45 of
  its rise over ambient at the tailpipe (prior). (Until 2026-12-22 an unsourced formula gave ~550 K
  at 3000 rpm and light load.)
- **The ramp is slow,** a lag of seconds, so the exhaust note drifts as the
  engine heats up under load. **[call]** This is the one non-geometric state
  the network carries.
- **Mean gas flow is ignored** at first (no convection or Doppler inside the
  pipes) **[call]**.

### 5.4 Stability

Passivity is structural for a waveguide network with passive junctions and
lossy loops. It is also **measured**: with sources off, total stored energy must
not increase (§12).

### 5.5 Losses beyond wall friction

Added 2026-12-18 after the first spectrum analysis
(`docs/analysis/2026-12-18-spectrum.md`): with wall friction alone, resonances had
Q 100–400 (a metallic ring); measured car exhausts sit around 5–30. Each mechanism
can be switched off (`NetworkOptions`, `es-netir --no-...`) for measurement.

- **Junction (flow-separation) loss.** A series resistance on the narrow side of
  every area change, R = ζ·ρ·|u|/A, with |u| the local flow speed smoothed over
  5 ms (mean flow plus pulsation) and ζ the mean of the Borda–Carnot expansion
  ((1−σ)²) and contraction (≈0.5·(1−σ)) coefficients. The tailpipe exit loses the
  jet's dynamic head (ζ = 1), which scales the open end's reflection by
  (Z−R)/(Z+R). Losses grow with load; with no flow they vanish.
- **Turbulent wall friction** (2026-12-22): Δp = f·(L/D)·½ρu|u|, f = 0.025 (steel at Re 1e4–1e5,
  Moody), as a loss per pass with |u| smoothed over 5 ms. About 1 dB on the outside level.
- **Absorption.** A first-order high shelf per direction in the pipe (unity at DC,
  its DC group delay removed from the line so low modes keep their tuning): cat
  monolith 6 dB above 1.5 kHz; packed straight-through cores 40 dB/m above 500 Hz;
  chambered mufflers 4 dB above 1 kHz per chamber, turbo-style 10 dB above 700 Hz.
  These are physical priors, to be calibrated against references (A2).
- **Chamber bypass.** A 1D wide element reflects as an area step at every
  frequency; a real one stops doing so above its first cross mode,
  1.84·c/(π·D). A narrow parallel pipe (inlet diameter) behind a series compliance,
  and a series inertance on the chamber, form a lossless crossover at that
  frequency, referenced to the inlet pipe's impedance. Above it the chamber is
  close to transparent (measured: within 2–5 dB of a bare pipe).
- **Centre resonator** is a packed perforated straight-through core (the usual car
  centre silencer), not an expansion chamber.

### 5.6 Strong waves steepen (in, tested, switched off)

At full load the header pulses reach ~0.5 bar, where a crest travels faster than a trough:
c(1 + (γ+1)/(2γ)·p/p0). `Pipe::setFiniteAmplitude` does it by arrival time: each sample lands when its own
speed says; one that catches an earlier one is absorbed (a shock; it can lose energy, never add it).
One travelling wave agrees with Fubini's solution to 0.1 dB (`test_waveguide.cpp`). It is **off**
(`NetworkOptions::steepening`): with it a fuel cut came out 6–23 dB(A) *louder* than full load,
where our recordings have falling revs within −2 to +9 dB of rising ones. Likely reason: it treats the two directions as
independent, while in a ringing header each wave runs through the other. At full load it would add 0–3 dB(A).

Series elements live on junction ports (`Network::Port`): each pipe end is a
Thevenin source (2·in, Z) behind R, an inertance and a compliance (trapezoidal
companions); their stored energy counts in `energy()`.

## 6. Layers

Every layer has the same contract:

```cpp
struct Layer {
  // reads the engine state, writes into its injection points this sample
  virtual void process(const EngineState&, NetworkPorts&, int nSamples) = 0;
  // accurate | cheap; mute; solo
};
```

- **Mute and solo** (G5). Solo plays the layer through the full network with
  every other layer silent.
- **Accurate and cheap slots** (G6). Each layer has an `accurate`
  implementation and later a `cheap` one, switchable live with a short
  crossfade.
- **CPU timing** (G9). Each layer is timed per block, and the network
  separately.

The layers below are in the agreed build order, **largest contribution first**.

### 6.1 Combustion and exhaust (first)

- **Injection point.** A pulse at each cylinder's exhaust valve, at that
  cylinder's computed EVO angle.
- **Pulse model.** The blowdown pressure pulse is a fast rise and a decay
  lasting the valve's open duration (fixed in crank degrees, so it shortens in
  time as rpm rises). Turbulent noise is added on top, shaped by the flow
  through the valve.
- **Amplitude.** Follows cylinder pressure at EVO, so it rises with trapped
  charge (load) and falls with expansion ratio.
- **Brightness.** Rises with load and rpm (sharper rise, more noise).
- **Cycle-to-cycle variation.** Pulse amplitude and timing vary from cycle to
  cycle and cylinder to cylinder. The variation is higher at idle and light
  load, a few percent at full load. It is essential to plausibility, and it is
  driven by state, not added as decoration.
- **Overrun.** Fuel cut removes pulses (the limiter stutters). Afterfire is
  physical (§6.1.1), decided by the engine's fuel system, not a setting.

**Burn and spark (2026-12-18).** The heat release is a Wiebe curve (a = 5, m = 2)
whose length follows the engine's speed and whose start follows a spark at MBT:
- 10–90% burned takes ~20° at medium speed and part load (0–10% ~15°, 0–50% ~25°,
  0–90% ~35°), and in crank degrees the burn lengthens about as rpm^0.2: MIT 2.61
  lecture 9, "SI engine combustion I"
  (https://web.mit.edu/2.61/www/Lecture%20notes/Lec.%2009%20SI%20engine%20combustion%20I.pdf).
  So the Wiebe length is 40.3° at 2000 rpm.
- MBT spark: 50% burned about 8° after TDC (7–9°): Cains, Pates, Warth, SAE
  2012-01-0902; ionization-control patents (US 7,086,382 and family) report 7–9°.
- Cycle-to-cycle variation is mostly in early flame development, so phasing (MIT
  2.61 lecture 10): each cycle's burn length varies, so slow cycles burn late.
  Its spread (twice the burn strength's) is a prior, not yet calibrated.
- Dilution (2026-12-19): the residual fraction of the throttled cycle,
  x_r = (1/r)(p_e/p_i)^(1/γ) (Heywood §5.5), lowers the laminar flame speed as
  1 − 2.06·x_r^0.77 (Metghalchi and Keck, Combust. Flame 48, 1982). The burn
  lengthens as 1/sqrt of that against its part-load reference (prior exponent),
  never shortens; misfire rises from none at S_L/S_L0 0.2 to every cycle at 0.05
  (prior). At idle this lowered 40–80 Hz by 3 dB and 2.6–5 kHz by 1.5 dB on the
  i4; elsewhere within 0.7 dB.
- A late burn slows as the cylinder expands: the burn is integrated sample by
  sample, its rate scaled by (V_MBT/V)^0.446 against the volume an MBT spark would
  have at the same progress (S_L ∝ T^2.18·p^−0.16, Metghalchi and Keck, along an
  isentrope), so an MBT burn is unchanged and a retarded one is still alight at EVO.

**The exhaust valve (2026-12-22).** Gas flows through it as through an orifice, compressible and choked
below a pressure ratio of 0.546 (Heywood, appendix C), at the temperature the cylinder's own mass gives (the header's, on
backflow), and expands to the header's pressure on the way, so the header receives the mass the cylinder loses (it took ~40 %
too little at full load). A preset's timings are at 0.006 in of lift (SAE J604), not at the seat, and a cam is 42–60° shorter
at 0.050 in: lift = sin^1.7 between seats 0.034 of the duration further out fits both. During overlap the cylinder also
breathes through the inlet valve. Before, the valve was all but shut while the piston still pushed, and the cylinder
squeezed its gas to 2–3.6 bar at TDC whatever the load: that pulse is why light load was as loud as full. The cylinder
now reaches the manifold's pressure by IVC at any speed (a fixed 3 ms lag overfilled it at high revs, light load).
Heat released late counts for more, (V/V_MBT)^(γ−1): 30° of retard makes the gas 1.155 times as hot (the patent's Fig. 1B: ~1.15).
The flat-plane V8 has the F355's timing (second hand, FerrariChat); the other road engines share one generic timing.

### 6.1.2 The tailpipe jet (2026-12-22)

The gas leaving the tailpipe is a turbulent jet: sound power 1e-4·M⁵ of its kinetic power ½ρu³A (the efficiency
used for the throttle hiss, §6.2; prior), so ∝ u⁸, with u the engine's mean mass flow at the tailpipe's temperature plus the
pulsation at the mouth; a haystack spectrum peaking at a Strouhal number of 0.2. Nothing at light load, the loudest part of a quiet
car's exhaust at full power. Directivity and the jet's heat are not modelled.

**Level against load** (A-weighted, averaged over 30–95 % of redline, load 0.32 → 1; `test_combustion.cpp`): i4 +12.7,
i6 +12.3, V6 +5.0, cross-plane V8 +5.4, V12 +2.7, flat-4 turbo +3.6 dB; a fuel cut is below full load in all. Averaged because
at one speed a single harmonic crossing a pipe resonance moves 10 dB. No measured levels were found to compare with.

### 6.1.1 Fuel and afterfire (2026-12-19)

Whether, why and when fuel reaches the exhaust is part of each engine's
specification (`engine.fuel` in the preset, with its `source`):
- **System.** Carburettor, port or direct injection. A carburettor cannot stop
  its fuel: no overrun cut, and its limiter can only cut the spark. At a closed
  throttle its idle circuit meters by sqrt(manifold depression) while the air
  past the plate is choked, so it runs rich as the vacuum deepens.
- **Control.** Overrun fuel cut (injection); a "pops" map keeps fuel on with the
  spark retarded `overrunRetardDeg` from MBT; the limiter cuts fuel or spark.
  `fuelDecision()` (EngineCore) turns state into fuel cut, spark cut and retard,
  for the sound and for the race car's torque alike.
- **Wall film** (x-tau, Aquino SAE 810494): a fraction X of the metered fuel
  wets the port, the film evaporates with time constant tau. Priors inside the
  reported ranges: port 0.25 / 0.2 s, carburettor 0.5 / 0.5 s, direct
  0.05 / 0.05 s. On a lift-off the film built at full load floods the thin
  overrun charge: a carburettor goes past the rich misfire limit (φ 2, prior).
- **Per cycle** (at IVC): trapped air from the residual fraction, fuel from
  metering and film, misfire lean (flammability limit), rich, or by dilution;
  at EVO the unburnt fuel, the air left, the burned gas, the temperature
  and whether the flame still burns. The temperature keeps the gas's enthalpy through the valve (first law, 2026-12-23):
  the first out as hot as the cylinder, T1 = P·V/mR, and the mean of it all T1·(1/γ + (p2/p1)(1 − 1/γ)).
- **The exhaust** (`Afterburn`): each charge is a parcel carried at the mean
  flow speed through header, collector, cat, mid pipe, muffler and tailpipe
  (lengths and areas from the exhaust spec). It exchanges heat with the wall
  (Dittus–Boelter); the walls follow the gas with a 50 s time constant (1.5 mm
  steel, prior) and cool along the system as the gas does (§5.3). Where the
  headers meet it takes in half its neighbour (prior). A lit cat (HC light-off
  ~550 K, 90 % when warm; Heywood §11.6) oxidises what it has oxygen for, quietly; its brick (~0.42 kg/l,
  1000 J/kgK, prior) takes the heat and the gas leaves at the brick's temperature.
- **Ignition.** Flammable means fuel against all the gas above the lean limit,
  against its air below the rich limit (gasoline 1.4–7.6 % by volume, widening
  with temperature: Zabetakis, USBM Bulletin 627), and air above the limiting
  oxygen concentration (~12 % O2): a trace of mixture in burned gas cannot burn.
  A flammable parcel lights from its own flame or a neighbour's (a flame lives
  5 ms in the collector, prior), or when the Livengood–Wu integral of the
  autoignition delay reaches 1: delay 1 ms at 1200 K with E/R = 20 000 K
  (iso-octane shock tubes near 1 atm, Davidson et al. 2002; approximate), and
  where two parcels meet, at the hotter one's temperature for those 5 ms. Fuel
  leaving the tailpipe lights in the outside air only if lean-flammable and
  still burning or above ~1150 K.
- **The pop.** Burning releases Q = fuel·44 MJ/kg (limited by its air), adding
  dV = (γ−1)/γ·Q/p at constant pressure, over L/(2·S_T): the parcel's length in
  the pipe and a turbulent flame speed of 10 m/s (prior), 1–30 ms. It is a
  volume source at the header's valve, the collector, the muffler inlet or the
  tailpipe junction, wherever the parcel is.
- **What it gives** (i4 lift-off from 6000 rpm, 2 s, `test_afterburn.cpp`):
  stock port injection none; a carburettor ~80 rich misfires and ~160 pops with
  a hot exhaust (~20 since 2026-12-22), a tenth of the heat with a cold one; a 50° pops map ~60 pops,
  all in the headers; none at steady full load.
- **Gear changes, the limiter and anti-lag** (2026-12-25). The car's physics turns the crank; until now it did not tell the sound why. A change up was heard at full load with the revs falling, a blip as fuel cut, and the limiter never: the physics cuts the
  instant it is reached and the sound looked 60 times a second. `Controls` now carries the throttle as it is worked in the change (`RaceCar::heardThrottle`), the box's cut, the limiter and whether anti-lag is on.
  - **Change up**: a manual box's driver lifts. Where `heldShift` is set (the rally car, the open-wheeler, the supercar, the V12) the throttle stays open and the control cuts: fuel, or the spark on a motorsport ECU; a crackle map keeps its fuel and fires late.
  - **Change down**: the pedal that gives the torque the change takes (`pedalFor`). A throttle takes 60 ms from shut to open (a prior).
  - **A motorsport ECU's spark cut** leaves out three cycles in five and fires the rest 50 degrees late. The 60 % is a tuner's figure, from [forum answers](https://www.hpacademy.com/forum/webinar-questions/show/gear-shift-with-ignition-cut/) read in a search's summary, which also has fuel cuts
    quiet and spark cuts banging; the 50 is a prior. The model agrees about why: with every spark cut nothing lights at any retard, and with three in five cut it lights from 40 degrees on, where the headers meet. The rally car on its limiter: some 20 bangs a second. The limiter goes in and out 5 to 6 times a second in second gear.
  - **Anti-lag** (the rally car set up for a stage, not the 4x4 courses): with the foot off above 2,500 rpm the throttle stays a fifth open, the fuel on, the spark cut as above, and the gas before the turbine is at 1,350 K ("over 1100 °C", [a magazine](https://autoevolution.com/news/how-anti-lag-systems-work-25222.html), read in a search's
    summary; the opening and the speed are priors). A second after the foot is off the turbo holds about half of its boost, against a thirtieth, and full torque is back in 0.4 s, not 0.6.
- **Not yet:** traction control's cuts are not heard. A bang is no louder than the engine at full load: its flame is slow (10 m/s, a prior). All the priors above await a recording with audible pops (A2).
- **Traction and stability control** (2026-12-25): the share of the torque they take is now the share of cycles left out, drawn at random: without fuel in an injected road engine, without a spark in a racing engine or a carburettor's, which then may bang. Real systems mix these with a late spark, and pick the cylinders in turn (which, and how much of each: not found).

### 6.2 Intake

- **Injection point.** A suction pulse at each intake valve (IVO/IVC) and flow
  noise through the throttle plate.
- **Network.** Runners, then plenum, then throttle-body restriction (opening
  set by throttle), then airbox (Helmholtz), then snorkel mouth, which is a
  radiator.
- **Character.** Gives induction roar at full throttle, and hiss and whistle
  at part throttle.

**As built (2026-12-18, `layers/Intake`, `Network::buildIntake`):**

- Its own network, ticked by the layer, radiating from the snorkel mouth in the engine
  bay (an enclosed source, §7). Runners, a plenum (a wide pipe), a throttle body, a
  duct, the airbox (a chamber with the §5.5 bypass and 5 dB of filter absorption above
  1.5 kHz), the snorkel. Sizes default from displacement and bore (`defaultIntake`);
  a preset's `intake` section overrides them.
- Inlet valve: from IVO to IVC the piston draws on the cylinder volume, which fills
  through the valve (orifice, Cd 0.6, two valves of 0.36·bore, sin² lift) from its
  runner, solved like the exhaust valve. At IVO the cylinder holds its residual gas
  (from the combustion layer), so at part load it puffs back into the runner.
- Each cylinder's cycle-mean flow is returned at its valve: the network carries the
  acoustic part, and the mean sets the operating point instead.
- Manifold pressure stays the function of load the combustion layer uses
  (`manifoldPressure`); the two are not solved together. The throttle plate is a series
  resistance at the throttle junction, its incremental value 2·Δp/Q at that operating
  point; once the flow chokes (below 0.528 atm) it is capped at 50× the throttle body's
  impedance, so a closed throttle cuts the roar off.
- Throttle hiss: jet noise at the plate (Lighthill, acoustic efficiency 1e-4·M⁵ of the
  jet's ½ρu³A), high-passed at 1 kHz, injected at the throttle junction.

### 6.3 Turbo (optional per engine)

- **Shaft dynamics.** I·dω/dt = τ_turbine − τ_compressor − τ_friction.
  - **Turbine torque** comes from exhaust energy flow (mass flow and
    temperature from the engine state).
  - **Compressor torque** comes from the boost and mass flow it delivers.
  - **Turbo size** sets inertia, and therefore lag. Size and shape also set
    blade counts and the turbine's flow restriction.
- **Boost feedback.** Boost feeds back into manifold pressure and trapped charge
  (§4.2), so a turbo engine gains torque as it spools. The wastegate caps boost.
- **Whine.** Compressor blade-pass frequency = blades × ω/2π, with the main and
  splitter blade families giving two partials. Amplitude follows mass flow.
  - **Through the network:** the whine is injected into the intake side, after
    the compressor, with a small share into the exhaust at the turbine (this is
    "the drone hitting the physical model").
- **Turbine in the exhaust.** The turbine is a restriction in the exhaust
  network, so it partly reflects and absorbs the pulses. That is why turbo cars
  sound muffled.
- **Turbo specification** **[call]**, deliberately with no compressor or
  turbine maps:

  | Parameter | What it sets |
  |---|---|
  | Compressor wheel diameter | inertia (scales with diameter^5) and the flow and boost scale |
  | Turbine A/R | restriction and spool rate |
  | Main and splitter blade counts | whine partials |
  | Wastegate boost | boost ceiling |
  | Blow-off valve | fitted or not, and where it vents |

  A simple fixed-shape efficiency curve stands in for the maps.
- **Blow-off valve.** On throttle lift with boost, the blow-off valve vents a
  noise burst into the intake (or to atmosphere, configurable).
- **Surge flutter.** Compressor surge flutter when no blow-off valve is fitted
  (built 2026-12-18, below).

**As built (2026-12-18, `TurboModel` in the vehicle, `layers/Turbo`):**

- Shaft: compressor work from Euler work ψ·U² (ψ 0.9) at a fixed-shape efficiency in
  the flow coefficient (peak 0.76 at 0.06, read from the flow smoothed over 20 ms).
- Compressor flow and charge pressure are dynamic (Greitzer), every sample: the inlet
  air column (1 m, inducer area) against the charge volume (3 L + 1.5 × displacement),
  drained by the engine and the blow-off valve. Characteristic: the held pressure rise
  past the surge line (φ 0.04), falling past choke (φ 0.16); below the surge line a
  rising branch down to 0.5 × at zero flow; reverse flow through the wheel as an orifice.
- Surge: closing the throttle with no blow-off valve drops the flow onto the rising
  branch and it cycles (flow reverses, the charge empties, the flow recovers). Flat-4:
  20–26 Hz for about 2 s, then it dies as the shaft slows; measured automotive surge is
  3–30 Hz (deep surge 3–10 Hz). The flow's departure from its 0.2 s mean is injected as
  volume velocity at the compressor in the intake network; whine and whoosh follow the
  compressor's work, so they flutter with it.
  Turbine: an isentropic nozzle (0.4·A/R·π(0.45·0.9·D)²) passing the exhaust flow sets
  the inlet pressure, η_t 0.68. Inertia 64·D⁵ (2.4e-5 kg·m² at 52 mm); friction 6e-7·ω².
  Updated every 16 samples.
- Boost feeds the manifold: the throttle map runs from the closed-throttle floor up to
  the charge pressure, so load exceeds 1 and torque and the combustion pulses grow.
  The clutch is sized for the boosted torque.
- Wastegate: a port up to 2× the nozzle area; the actuator spring opens it from
  0.65 × the set boost, and a closed-loop trim (integral, 0.3 s, held off below 0.6 × so
  it does not wind up while spooling) settles boost at the setting. A pure spring
  either drooped 35 % over at high flow or oscillated at 3–7 Hz.
- Blow-off valve: opens on a closed throttle against 15 kPa of boost, stays open while
  the throttle is shut; vents 0.7·A·√(2ρΔp) through a 22 mm port as a jet (Lighthill)
  heard as a point source in the bay, peaking near 0.2·u/d.
- Sound: whine (main and full blade-pass and a weak shaft order, tonal power
  1e-5·M_tip²·P_compressor, about what fan laws give; the shaft speed jitters 0.34 %)
  and whoosh (the compressor's broadband noise, the tones' power again over 1–12 kHz)
  injected at the compressor outlet in the intake network, with 0.3 of the main tone at the turbine
  in the exhaust. The turbine is a series resistance (p_in − p_atm)/Q, so the exhaust's
  static back pressure is right; it takes ~8 dB off the exhaust pulses.
- Muting: the turbo feeds two other layers' networks, so a muted layer now scales its
  own sources and a network's output stays open while any layer feeding it is audible
  (§3, Layer.h).

### 6.4 Engine block (mechanical)

**Combustion noise through the structure** (built 2026-12-18, `layers/Block`):

- The gas force on each piston, (P − p_atm)·A, read per sample from the combustion
  layer's cylinder pressure, drives 16 structural modes (Q 20, loss factor ~0.05),
  log-spaced from 450 to 3500 Hz for a 2 L engine and scaled by size (÷ cube root of
  displacement/2 L), with ±8 % jitter. Modal mass is a third of an estimated block and
  head (15 kg + 20 kg/L).
- Each cylinder couples to each mode by its position along its bank (bending-like
  shapes cos(π·n·x + φ), symmetric or not across banks). Cylinder-dependent coupling
  puts dense half orders into 0.5–3 kHz; the Rover engine-bay recording has the same
  density (firing harmonics only ~1 dB above the rest there).
- Velocities radiate as ρ/(4π)·dQ/dt from a point in the engine bay; a 2nd-order
  high-pass at 1 kHz/size stands for the radiation efficiency of a body small against
  the wavelength.
- **Calibrated 2026-12-25** on H. Stoffels, *Noise and Vibration Characteristics of Dual-Combustion-Mode Gasoline-Direct-Injection
  Engines* (Cambridge thesis). How much of a cylinder's pressure is heard at 1 m is the mean of five aluminium fours of 1.6–2.0 L
  (its fig. 3.51), within 3 dB a third octave from 500 Hz to 5 kHz; before, we were 7–12 dB loud from 400 to 1250 Hz and right above.
- The cylinder pressure trace now models the intake stroke (easing to manifold
  pressure) and compression from IVC, and each cycle's burn is decided at IVC so the
  burn can start before TDC. Before, pressure jumped at TDC, harmless to the exhaust
  (valve closed) but a click per cycle in the structure.

**The machinery's knocks** (2026-12-25), through the same modes. Stoffels finds the burn's own sound 15–30 dB under the whole engine
at 2000 rpm and 4 bar, so most of an engine at part load is these:

- **Piston slap**: at each dead centre the force on the piston's side turns round and throws it across its clearance (40 µm, a prior)
  under a force growing as the rod leans, from the gas and the piston's own inertia. It lands at 1.65 (R/m)^⅓ d^⅔.
  With no level fitted this gave 76.5 dB(A) at 1 m in all, against 76.6 measured; a curve by frequency (`kKnockDb`) then brings
  its bands from 630 Hz to 4 kHz within 7 dB (75.5 in all). It stands for the bearings' forces too. 500 Hz is 10 dB short: no mode lies there.
- **Valves** landing at their cam's closing ramp (0.015 mm a degree of cam) and **injector needles** (0.0045 N·s direct, a third of that
  into the ports; none with a carburettor or while the fuel is cut). Priors: no open source gives levels. At idle direct injection
  is 4 dB over the valves alone; at 6000 rpm and full load both are 19 dB under the engine.
- Not in: valves bouncing, chains and belts, wear, hydraulic against solid lifters, oil getting thicker when cold.

Still to add:

- **Combustion knock** carried through the structure (chamber gas modes, ~5–8 kHz).

### 6.5 Driveline

Built as §6.15.

### 6.6 Electric drivetrain (`layers/Motor`)

An electric preset has `engine.motor` (`MotorSpec`) in place of cylinders: two motors, one torque and
power curve for both (constant torque to the base speed, constant power to 13,400 rpm, then power falling as 1/speed, the
voltage limit of such a motor; that speed is fitted to the owner's 0-150 mph in ~18.5 s, and the 478 kW stands for the real car's
10 s boost, always on: no boost button), single-speed gears. A speed limiter fades the drive out from 157 to 162 mph (the owner's
understanding of the car, not checked against a source); on the level it settles at 158.
The other engine layers and the pipe network do not run. Only the drivetrain's own sound is made
(owner, 2026-12-21: no added sound, no simulated gears):

- **Electromagnetic orders** at multiples of the pole count (8, 16, 24, 32, 48 ... for 8 poles), the slot
  order (48) strongest, as measured on 8-pole, 48-slot traction motors. Part from the magnets alone, part with torque.
- **Inverter**: forces at the switching frequency ± 3 electrical orders, and at twice it (± 2), with
  Bessel amplitudes of the modulation depth, which follows speed up to the base speed.
- **Gears**: each mesh's tooth-passing order and harmonics, with load; sidebands from runout.
- Heard through housing modes, the stator's breathing mode among them. Each axle's motor follows its own wheels.

Priors: levels (~80 dB at 1 m flat out, not yet checked against a recording), tooth counts (23/71, 22/77, which give the
10.8:1 that 257 km/h at 21,000 rpm needs), switching frequencies (8 and 10 kHz), modes and damping.

**Battery** (`race/sim/Battery.h`): 80 kWh usable, resistance heating, cooling, and less power when low, hot or (for
regeneration) nearly full. Priors: resistance 0.06 ohm, thermal mass, cooling, the derating curves.

**Regeneration** (`RaceInput::regen`, `EngineCore::stepMotor`). The accelerator asks for a speed: half of its travel is half the top speed, and
what lies between that and the car's own speed is how hard it drives or brakes (the owner's account of such a car; `EngineCore::coastPedal`). At a quarter, a half
and three quarters it settles at 38, 75 and 113 mph, the air having to be paid for. Braking grows as the pedal is let up, alike at every level up to that level's most, a constant
force until the battery's power limit takes over: nothing (coasting), 0.056 g (with the drag, what the saloon's engine braking comes to in its second gear), halfway from
that to the most (the default, and the computer drivers'), and the most, 0.20 g or 0.25 in a track setup (the owner's figures), twice: at level 3 and with one pedal,
which goes on to a stop and holds the car on its brakes from 3 km/h (a maker's manual). The others end by
17 km/h (10 mph, the owner's), and the car rolls on to its creep.
A full battery takes nothing, so lifting off then does nothing, as that manual warns. The brake pedal is blended: the total and its split between the axles stay
the brakes', the motors do what they can of it within 0.6 g (0.35 g with ABS at work), lift-off included (published for this class of car), and the
discs do the rest, coming in by degrees from 0.7 of what the motors can do. Regeneration lights the brake lamps above 1.3 m/s² (UN R13-H, from memory). Priors: level 2, the 3% of free play at a stand, the hold's force.

### 6.7 Wind (`layers/Wind`, the race only)
- One broadband source at each windscreen pillar, from the air speed the car's physics reports (its own speed, less
  in a wake) and its drag area.
- p² ∝ U^6.3 (far field, SAE 2015-01-1531, from its abstract; 5.7 at the driver's ear). Band 100 Hz, 1 kHz and 3 kHz
  corners at 130 km/h, all in proportion to U.
- **Priors**: 84 dB at 1 m a side at 130 km/h for 0.65 m²; p² ∝ drag area; 4% gusts over 10 m eddies. No whistles, no
  yaw, no glass: the cockpit view hears it as with the windows open, as it does the engine (§7).

### 6.8 Rolling tyres (`layers/Rolling`, the race only)
- The EU method's rolling noise for a light vehicle (CNOSSOS-EU, Directive (EU) 2021/1226, table F-1): sound power per octave,
  A + B lg(v/70 km/h), 63 Hz-8 kHz, on its dry reference asphalt. A quarter to each wheel on the ground;
  pressure at 1 m is the power less 8 dB. The method covers 20-130 km/h; the game carries the slope on past it.
- **Gravel** (2026-12-22): the same, +3 dB(A) in all (a car at 7.5 m was measured 3-4 dB(A) louder on gravel than on asphalt at
  50 km/h and 2 at 70: Leipus et al., Baltic J. Road Bridge Eng. 5(3), 2010). Prior: the shape, +8-11 dB to 500 Hz
  (rough ground) and +6-10 above 3 kHz, where the sound is single stones (30 a metre and wheel, 1.5 ms each):
  a crunch at a crawl, a roar at speed.
- **Grass**: no measurement found; prior, 3 dB(A) quieter than tarmac (the owner's judgement): more below 500 Hz, 3-6 dB less
  tread slap and air pumping above. Each wheel sounds its own surface.
- **Wet road** (2026-12-23): splash above 600 Hz. Measurements disagree: 8, 10 and 15 dB(A) more by three authors, none by a fourth (reviewed in
  TRL LR 601, 1973); here 7-8 dB(A) at 70 km/h under a standing film, less at higher speed (that report's lorry tyres: 26 lg v wet, 34 dry). The
  split by octave, and in proportion to the film, are priors.
- **Kerbs** (2026-12-23, `es/Ridges.h`): a tone at speed over the ridges' spacing, and its overtones. Measured on sine strips 7.9 mm deep every
  0.36 m (Caltrans, "Optimal Sinusoidal Mumble Strips", 2018, Figs. 23-25, 35-37, 50, read off by eye): 88 dB at 7.6 m from two wheels at 27 m/s, about as v^4
  below that; 105 dB at the driver, the same at 9, 18 and 27 m/s (through the structure, §6.9). In proportion to height (our kerb: 12 mm every 0.45 m, itself a prior).
  Above 27 m/s, 30 lg v: a prior. The other cars' kerbs have no tone.
- **The output** is turned down, both ears together, when it would pass 1.2 of full scale before the soft clip, and let back in 0.25 s: a kerb is 20 dB over the
  engine in the cabin. Below that nothing changes.
- **Snow** (2026-12-25): over dry asphalt, by octave from 63 Hz, 0, 0, -5, -12, -18, -14, -11, -8 dB: a car on a snow tyre passing at 40 km/h
  (Shimoda, Ishibashi and Oshima, [J. Japanese Soc. Snow and Ice 43(3), 1981](https://www.jstage.jst.go.jp/article/seppyo1941/43/3/43_3_163/_article/-char/en),
  Fig. 4a, read off by eye). Its engine was running, so the tyres alone may lose more. Inside, nothing is lost below 200 Hz and some 8 dB above (Fig. 5; §6.9).
  Spiked tyres sound as others do there on snow. Other speeds, deep snow, and a slide's hiss (as grass) are priors.
- Not in: tread pattern, tyre width, load; a slick is as loud as a road tyre.

### 6.9 Through the structure (`layers/Structure`, the driver's seat only)
- **Engine**: the reciprocating parts' force on the block, all cylinders, upright and sideways (`Combustion::shakeUp/shakeSide`; a four's
  second order comes out within 3% of the textbook's 4 m r w² r/l, a V12 and a cross-plane V8 cancel), and the crank's torque ripple over
  0.6 m between mounts. Each passes a mass on springs: 10 Hz (12 in roll), 1/20 critical. Then 55 dB re 20 uPa per newton, 30-500 Hz.
  **All of these after the forces are priors**: no paper with the numbers could be read.
- **Road**: measured at a minivan driver's ear on rough rollers at 80 km/h, 30-300 Hz, read off a plot
  (par.nsf.gov/servlets/purl/10060455, Fig. 2): 62, 66, 69, 55 dB in the octaves from 31.5 Hz for two wheels. 13 lg v (Archives of
  Acoustics 44(2), 2019, table 8). Priors: tarmac 9 dB smoother than the rollers, gravel 2-6 dB rougher, grass rough only below 100 Hz.
- `RaceCarSpec::engineMounts`, `bushes`: stiffness against a road car's. Twice each with the track setup; the electric car's bushes
  1.5; the single-seater's engine is bolted in. Open cars get 10 dB less. Priors.
- With it the structure leads the airborne tyres below about 200 Hz, as papers say of real cars.
- Not in: the electric car's motors and gears, exhaust hangers, rocking couples (V6, cross-plane V8), a body's own booms.

### 6.10 The direct model: a whole engine without waveguides (`es/Direct.h`, `render/DirectFit`, 2026-12-23)

At a steady speed and load the full model repeats itself every two turns of the crank, but for its noise. `es-render --direct` holds it at 26 speeds and 6 loads (7 with a
turbo) and stores, for each: the half-orders' strengths and phases to 12 kHz; the noise left over, in thirds of an octave, and how it swells through the cycle; and how far the crank
runs ahead and behind from firing to firing. One delay is taken out of the whole table, so that neighbouring speeds agree in phase. The sound is folded by the crank's angle, not
by time. So the model is as parameterised as the full one: change a pipe, make its table again (5-15 s). `presets/direct/*.esd`, one per preset; a test fails when a preset has changed since.

`DirectVoice` builds one cycle from the table every 512 samples, crosses to it, and plays it at the crank's speed; the noise is frames of random phase shaped by the bands.
Between loads the orders blend with their phases (the pulse passes through nothing where the flow through the valve turns round, near load 0.35); between speeds, strengths
apart from phases. The tyres' roar (§6.8's levels) goes with it.

`OtherCars`: up to eight, each at 1/r, late by r/343 s (Doppler follows from that), through air that takes 29.7 dB a km at 4 kHz (ISO 9613-1, 20 C, 50% humidity, as one pole), to
two ears (§7), then through the listener's body when the cabin is closed. No echoes, no direction to an exhaust, no steady-state error of heat: a car just come off
the throttle sounds as if it had been off it for long. Checks: `ES_NO_OTHERS=1`, `ES_ONLY_OTHERS=1`.

**Shifts and lift-offs** (2026-12-26). An engine whose box shifts with the foot down (`heldShift`: the turbo four, the open-wheeler, the V12, the supercar) has one more row, `held`: full load
with its fuel or spark cut as `fuelDecision` cuts it, from the full model like the rest. At 6200 rpm the turbo four's cut spark is 100.0 dB at 1 m in the full model and 100.9 in the cheap one; it had been heard as with the foot off, 94.
And the supercar's crackle on the overrun, which its table's closed throttle always had, is now used: the game had asked for that row only when the fuel was cut, and a crackle map keeps the fuel. In 90 s of a computer driver's
lap that is 19.5 s of crackle, and 20 to 30 shifts a car. **Limits**: bangs that come at random are noise swelling through the cycle, not single bangs; with the fuel cut the pipes ring sharply, and between the table's 26 speeds the level is up to 7 dB out either way
(open-wheeler; 8 on the V12), right at them; a shift crosses several. No row for a road car's rev limiter (only a player meets it). Not judged by ear.

**Blow-off valve** (`race/sim/HeardTurbo`, 2026-12-26). Each computer-driven turbo car has the full model's shaft (§6.3) running beside it at 4 kHz, for its sound only: its boost for driving is still `BoostLag`'s. At those steps it settles at the same boost as at 48 kHz
and vents within 1 % as much. What the valve lets out reaches the cheap sound once a frame, evened over 8 ms, as the same jet (`VentJet`, shared with the `Turbo` layer) through the same bonnet (10 dB and a 1.2 kHz pole).
On the Grand Prix circuit the turbo four vents about four times in 90 s, 0.6 to 1 bar, 100 to 110 dB bare at 1 m: some 62 dB at 10 m. The wheel's whine on the way down is not there: the table has it at each load's steady boost.

### 6.11 Blows and scrapes (`layers/Crash`, the race only, 2026-12-23)

The game had damage and no sound for it. `RaceCar::blow()` counts the body's blows (walls, posts, trees, other cars, the floor on the ground) with their closing speed and how soft the other thing is, and gives the
speed along a wall. The layer makes three sounds of a blow, all from one picture of the metal giving way:
- **The thud**: the force of the whole front stopping, up in 6 ms and gone after the crush's duration (2 d / v on Campbell's line: 95 ms at 30 mph), shaking the body's low tones (34 to 480 Hz, Q 3.5), which radiate little below about 100 Hz.
- **The bending**: a crushed member folds a length at a time and its load climbs and drops with each fold, so the force pulses at speed over fold length (4.5 cm a rail, 11 a wing or bonnet, 24 a side) and slides down in pitch as the car stops.
  Then parts left hanging give way one by one for about a second, each slower, with its own thud and slide.
- **The crumpling**: small buckles wherever metal folds, up to 48,000 a second, their energies by the power law crumpled sheets follow (exponent 1.45, within the 1.3–1.6 of Houle and Sethna 1996; the method: Cirio et al. 2016).

- **Spectrum**: 51 % of the energy below 500 Hz, 30 % to 2 kHz, 19 % above, the averages of crash tests' recordings (Neale and Terpstra, Proc. Meet. Acoust. 1, 015001, 2007); ours outside 51, 28, 21.
- **Level**: 145 dB peak in the cabin for "a typical crash" (Rouhana), taken as 30 mph into a wall; in proportion to the speed (136 dB at 5 m/s).
- **Shape and mix** (2026-12-24): the owner heard the first version as "a little crunch" (60 clicks in 0.08 s), the second as "crackles", with thud and bending missing: it was clicks only. Fitted now to crash tests at the IIHS laboratory
  (real-time clips on the Internet Archive, `iihs-crash-videos`; no licence stated: measured only, none in the repository). Ten impacts from the floor, tenth by tenth of a second, median: 0, -4, -7, -10, -11, -12, -14, -15 dB, -18 at a second
  (the hall's echo is in it); ours 0, -3, -7, -12, -15, -18, -13, -15, -22. Peaks 12 to 15 dB over the mean, ours 13 to 17. **Inside** (one test recorded on board, its airbags in it): 93 % below 500 Hz and mostly below 120, 20 dB
  down in 0.3 s; ours 92 %. An earlier fit to one recording with a camera's level control (Sim et al., ASA 2019) made it last a second at full level, which none of the ten do.
- **Priors**: that speed, the fold lengths, the tones and their damping, how many parts settle, how the time grows with the speed, a scrape 30 dB under a blow.
- **In the game** the engine already plays near full scale: a crash is 50 dB over it. Held to its sharpest click by the limiter it came out 4 dB over; what is more than 20 dB over now goes up to 9 dB into the soft clip, as in a camera's microphone (a choice, not a source): 50 mph into a wall is 9 dB over the engine in the cabin and 25 outside, and covers it for a second or two. The new version not judged by ear.
- **The other cars'** (2026-12-23): each has its own `Crash` and `Tyres` behind its length of air (`es::OtherCars`), so a slide or a crash up the road is heard from there: 30 mph into a wall 10 m off peaks near 119 dB at each ear. Seven cars all
  sliding and struck cost 0.3–0.7 ms of a 5.3 ms block (busy machine).
- **Glass** (2026-12-24): toughened glass holds its strain (faces pressed to 100 MPa: 22 kJ/m³), some 35 J in a side window of 0.4 m², let go as it breaks. Patents of glass-break alarms put the sound in 3.8 to 5.5 kHz (3 to 7 in another), lasting 80 ms for a pane a foot square and 150 ms for two feet by three (US 5117220 and, from search summaries only, others; panes of buildings, not cars), and the falling pieces' tinkle near 6.5 kHz. Here a thousandth of the strain is heard and a ten-thousandth of the crumbs' fall (priors): 122 dB peak at 1 m. A cracking windscreen is snaps in the same band, 6 dB under (a prior). At a 6 m/s blow to a door it adds 2 to 3 dB from 3 to 7.5 kHz in the cabin; from outside (under 1 dB), and for the windscreen in a 10 m/s crash (0.3 dB), the metal covers it. Not judged by ear.

### 6.12 Pieces landing (`Clatter`, 2026-12-23)

Shards and wings came down in silence. Each landing, and each piece a car runs into, now rings as the free thin plate it is, from its own length, width and thickness: bending tones 1.028 h cL / L² and 2.757 times that, along and across,
and twisting tones h cs / (L W) and twice that (textbook thin-plate results). The speed is that of the corner that strikes, fall and tumbling together. The tones share at most what the bounce loses, (1 - 0.3²) of half (m / 7) v², and radiate as a free
disc of the plate's area does, 0.03 (ka)^4 of a wall's. It reaches the ears as the other cars do: distance, delay, direction, and in a cabin the glass. A 15 cm shard landing at 4 m/s: 118 dB peak at most at 1 m, 1.3 % of the blow's energy
as sound. Priors: the plastic (2 GPa, 1,000 kg/m³, loss 0.04) and the wing's sandwich, the contact's length (0.4 ms on tarmac, 4 on grass), the damping lying in grass. Not judged by ear.
Each tone dies by the material's loss and by what it radiates, rho c sigma a face against its weight.

- **At most a hundredth of a blow's energy is heard** (2026-12-24; a prior: no measurement of a dropped sheet was found). The thin-plate formulas alone gave a wing 18 % and a braking board 150 dB, neither credible.
- **Braking boards** (1.6 by 1.2 m, 4 kg/m² of thin aluminium sandwich: priors): heard as they are knocked off the post and again as they come down flat, six of the sheet's hundreds of bending tones, 130 Hz to 3 kHz. 138 dB peak at most at 1 m; grass takes nine tenths of it (a prior).
- **Sliding pieces and boards**, the six loudest: a knock each 2 mm on the piece's own tones, dulled by lying on the road (loss 0.25, a prior). The pressure grows as v^0.85, between the measured 0.7 and 0.96 for dry rough surfaces (Ben Abdelounis, as cited in [arXiv 1310.5252](https://arxiv.org/pdf/1310.5252)). How loud is a prior: a ten-thousandth of friction's power at 10 m/s, so there a shard has 78 dB at 1 m, a wing 94, a board 98; 15 dB less on soft ground. The air's delay is left out for these.
- Not in: a car driving over a board that lies flat. Not judged by ear.

### 6.13 Rain on the car, and its wipers (`layers/Rain`, the race only, 2026-12-24)

- **Drops** land at random on the roof and windscreen, 1 mm and larger, by Marshall and Palmer's law at Gunn and Kinzer's falling speeds: 930 a m² a second at the game's 6 mm/h. Each gives up all its momentum, its force peaking at
  0.9 ρ v² D² (measured: 0.82 to 0.99, [Sanjay et al.](https://arxiv.org/html/2311.03012v3)).
- **The panels** (0.7 mm of steel with damping pads; 5 mm of laminated glass) take power by a plate's mobility, lose it by their loss factor and radiate into the cabin. Checked against a laboratory's heavy rain (40 mm/h) on bare sheet: 56 to 60 dB(A)
  for some 61 published for open metal roofs (makers' figures, weak). At 6 mm/h: 42 dB(A) stopped, 67 at 30 m/s, where the windscreen meets more drops and harder.
- **Wipers**: heard below 500 Hz with peaks near 300 and 500 ([VTE, March 2022](https://issuu.com/optusnet49/docs/vte_march_2022_ezine/s/15181406)); the sweep 39 dB, the blade's flip at each end 45.
- **The ear** (`Synth::setEarAdapts`, the game only): 42 dB beside an engine at 90 is under what loudspeakers show, so below 62 dB the whole sound is raised slowly, by 20 dB at most (2 s up, 50 ms down). A choice, not a source.
- **Priors**: the panels' losses, the roof's lining, the cabin's absorption, the wipers' two levels. No level measured in a car in rain was found that could be read. Not judged by ear.
- **Round the car** (`Rain::around`, heard outside a closed car, from all sides): measured over two months of nights at three places in Japan ([Kobe University](https://da.lib.kobe-u.ac.jp/da/kernel/90009294/90009294.pdf), its figures 9 and 11):
  at 6 mm/h 43 dB(A) over gravel, 52 under trees, 56 among buildings; level from 1 to 4 kHz in thirds of an octave. The streets count as among buildings; trees by the crowns within 50 m, each by 1/r² (`leafiness`). Priors: tarmac and grass as
  gravel; half the ground under crowns makes a wood; a tenth of the sound is single drops near by. Through a closed car's body it is left out: its own roof is louder.
- **An open car** hears the same drops on its bodywork through the open air, 8 dB down; its missing roof is not taken out (a simplification).

### 6.14 A damaged engine (`EngineState::whole`, the race only, 2026-12-24)

An engine that has lost power to a blow (§17: 0.6 of it left once the cooling is hit) misses, as often as it has lost power, in as few cylinders as that takes, side by side: three of a six, each firing one time in five. Nothing else is set: the unevenness, the
crank's shake and the unburnt fuel's pops come of the model. A four at 3000 rpm has 81 % of its exhaust under the firing frequency, against 0.1 % whole. Weighted as the ear is, a six, a V8 and a V10 are as loud as before or 1 dB quieter; below 150 Hz, where a whole engine's cylinders cancel, they
are 15 to 30 dB louder.
- **Priors**: that lost power is lost cylinders, and which ones; that it comes with the blow (an engine without coolant takes minutes to fail: repair shops' figures, weak). Not in: the other cars' (their cheap sound has no single cylinders), an electric car's (its power falls evenly), knocking bearings. Not judged by ear.

### 6.15 The gearbox (`layers/Gearbox`, 2026-12-25)

- **Whine**: each pair of teeth in mesh at its teeth times its shaft's speed, twice and three times that, and a shaft order either side: the gear's own pair and the final drive's; in a box with its shafts in line (the saloon, the muscle car, the truck) the input pair too, and none of either in a gear of 1.
  How loud: Masuda's equation, dB(A) at 1 m from helix angle, ratio, contact ratio, tooth speed and power (within 5 dB of its authors' tests), as given by Menkuc et al., Int. J. Automotive Science and Technology 5(2), 2021; the one figure they leave out, the teeth's vibration over their static deflection,
  is 0.52 by their worked case. Straight-cut teeth in the single-seater, the two motorcycle-engined cars, and any car's reverse; 28 degrees of slant elsewhere (a prior).
- At full throttle a hatchback's box is some 20 dB under its engine block, the single-seater's 4 dB.
- **Knocks**: the driveline's play (0.05 rad at the crank) is crossed as the torque turns round, and what the engine's side has gained in speed is spent on the teeth; a change of gear spends what a synchroniser (0.1) or a dog (0.3) leaves of the shafts' difference. They ring the casing.
- **Starter**: its pinion on the ring gear (10 and 135 teeth) and its planetary gear, straining at each compression. In the lab app only: the race starts with engines running. Shift blips and cuts are the physics' own and were heard already.
- **Priors**: tooth counts (from the ratios), the harmonics' shares, the casing's modes, the play, 1.5e-6 of a knock's energy heard, the starter's 72 dB.
- Not in: other cars' boxes, the clutch's judder, a differential's hum, the way into the cabin through the mounts (it comes in as the engine's airborne sound does).

### 6.16 A supercharger (`EngineSpec::supercharger`, `layers/Supercharger`, 2026-12-25)

An option of the engine model. Two cars have one (2026-12-26; the owner left the choice open): the V6 coupe and the muscle coupe. A Roots blower on a belt, the throttle before it, a bypass round it.

- **The engine**: it passes a fixed volume a turn whatever the pressure, less a slip (600 rpm's worth, a prior, and what its inlet and clearances cost, `delivery`), against 0.85 of the engine's own; the charge is denser by their ratio, and hotter for 60 % efficiency (a prior). The belt takes dp V a turn.
  A 2 L blower at 2.2 times the crank on the 6 L V8: 1.15 bar at 4,000 rpm, the charge 1.5 times as dense, 1.4 times the torque at 2,000 rpm and 1.6 at 6,000. Both the car's physics and the sound get it from `EngineCore`.
- **The whine**: two rotors of three lobes open six pockets a turn, so at twice the crank's speed twelve pulses a crank turn. (A search's summary of [Eaton's paper](https://saemobilus.sae.org/papers/development-eaton-supercharger-870355) and others gives three lobes twisted 60 degrees, and 1.475 L a turn up to 12,000 rpm for
  [the 90 cubic inch one](https://www.therangerstation.com/tech/eaton-m62-m90-m112-superchargers/).) Each pocket is filled from ahead at a stroke, V dp / (g p) of air, and the flow in is 2 % uneven; 5 % of the first gets past the rotors to the intake's mouth, and the twist spreads each opening over 0.6 of the time to the next.
  Those three figures are **priors**, so its level is one: no measured level was found. With the throttle nearly shut it moves thin air and is 8 dB down.
- **The two cars.** The V6 coupe: an Eaton M90 at 1.75 times the crank (12,000 rpm at the red line), as [factory-supercharged V6 coupes](https://www.wikipedia.org/wiki/Ford_Thunderbird_(tenth_generation)) had: 12 psi at 5,600 rpm,
  to which `delivery` is fitted (0.86); compression 8.6:1 (a search's summary, its page not named). 155 kW becomes 207, 284 Nm 362. Not in: that car's intercooler. The muscle coupe: a 142 cubic inch street kit at 1.95 times the crank (retailers' listings, by a search's summary),
  `delivery` (0.73) fitted to the [6.3 psi measured](https://www.streetmusclemag.com/?p=5788) on a 5.7 L engine with the next size up, compression 8.6 by a [retailer's advice](https://www.jegs.com/tech-articles/types-of-superchargers-what-superchargers-are/) of 8 to 9. Both lose 6 % of their plain torque to the lower compression.
  At full throttle the whine holds from a twentieth to two thirds of all the sound's energy in the cabin, the most in the muscle coupe near its red line: the priors above decide that, and nobody has judged it by ear.
- Not in: the timing gears' and the belt's own noise; screw and centrifugal blowers; an intercooler; one together with a turbo.

## 7. Listener

**[call]** At first there are two positions:

- **Exterior rear**, a few metres behind the car.
- **Engine bay.**

Each radiator (each tailpipe, the intake mouth, the block, the gearbox casing)
has a position. The listener applies distance gain and delay per radiator, so
dual outlets comb naturally. The output is stereo.

Stereo is a head between two ears, facing forward: the path round it to each ear (Woodworth), and the highs lifted at
the near ear and shadowed at the far one (Brown & Duda 1998; its constants, alpha 0.1 at 150 degrees and a radius of
8.75 cm, are from memory). Lows reach both ears alike. Until 2026-12-21 an amplitude pan did this, and a source more
than 30 degrees off the middle was in one ear alone: the intake, in the engine bay.

Sources inside the engine bay (the block; later the gearbox casing) are marked
`enclosed`. Heard from outside they lose 10 dB to the bonnet and undertray and are
low-passed at 1.2 kHz by the body's shadow; with the bonnet up (engine-bay position)
they are heard directly. With this, from behind the car the exhaust leads the block by
3 dB (I4, heavily muffled), 7 dB (V12) and 10 dB (V8).

Muting gates a layer's output (its point sources; for the combustion layer the
exhaust's open ends); every layer still runs, so the block can be heard solo.

**Cabin** (the race's cockpit view): the ear is at the driver's eye (`CarStyle::eye`). A roadster and the single-seater
are open (`CarStyle::closed`) and hear everything directly. In the others (`Listener::setClosed`):

- **Body.** Every source is 17.5 dB down with a third-order low-pass at 3.2 kHz. This is the measured difference with
  the windows up, 15-20 dB to 1.6 kHz and 50 dB at 10 kHz (InterNoise 2001, a paper on car audio, **read only as a
  search extract**: the page is gone, so the outside microphone's distance is not known, and its source was inside). A
  sheet of 4 mm glass alone would keep out more (27 dB at 500 Hz by the mass law): real cars leak at seals and vents.
  One curve for every path and car is a simplification: a dashboard's insulation differs from a side window's.
- **Reflections.** 38% of the energy comes straight from the panels and 62% off the cabin's surfaces: 3.35 m3
  (COMSOL's saloon), a 60 dB decay in 0.07 s (**a prior**: papers say only that it is too short to measure easily), so
  7.7 m2 of absorption, and panels 0.7 m from the ear. Eight delay paths feeding each other carry it; the ears hear the
  lows alike and the highs apart, as two points 0.17 m apart do. Lengths and signs were chosen by calculation for the
  evenest response, not measured from any car: no real cabin's modes are in it.
- **Floor** (2026-12-22): the tyres (`RadiatorTap::under`: rolling and slides) come through the floor and arches, not past the
  windows' seals, so they lose a further 6 dB an octave above 500 Hz (a panel's mass law). **The 500 Hz is fitted**, to closed cars'
  levels at 130 km/h: 32 measured 62-77 dB(A) (Auto Świat, 2010; the best and worst of its tests, so about 70 in the middle). The
  same corner then gives 66-69 at 100 km/h and 67-71 at 113 (the flat-plane V8 74), against a saloon's 66 (Archives of Acoustics
  44(2), 2019) and 64-68 (Car and Driver, 70 mph). No measurement of the path itself was found. Every closed car has the same one.
- **Broken windows** (2026-12-28, `Listener::setOpen`): each hole lets sound in two ways. An ear with a clear line through it to a source hears that source as if
  there were no car. The power falling on the hole also fills the cabin, to 4 S cos(angle) / A of the strength outside (the textbook balance of a room; S the hole,
  A the 7.7 m2 above). So a source on the window's side comes up to its open-air level, about 20 dB up at 500 Hz and more in the treble, and one on the far side rises
  by 2-3 dB up to 2 kHz. The wind at that side's pillar comes in with the rest, at §6.7's level, which is an open window's. The other cars and the echoes, which reach
  this as two ears' sound, come in by the window on each ear's side. **Calculated, not measured**: no measurement of a car with its window out was found. **Priors**: the holes'
  sizes and places (one saloon's, for every car), the softness of their edges. Not in: the throb an open window can give at speed; a door torn off.
- Sound carried through the structure comes in beside this (§6.9). Not in: differences between cars.

### 7.4 From beside the road (`es::AirPath`, `Beside`, 2026-12-28)

- The way a sound comes to someone standing still: 1/r, r/c late, its highs lost to the air, and two ears. The other cars have always come so; now a television camera can
  hear the player's own car the same way (`Controls::beside`), with its echoes from there too.
- **Doppler** is that delay changing. The delay is taken from where the car was when the sound left it, so a car at v is heard c / (c - v) higher coming and c / (c + v) lower going;
  its distance now would give (c + v) / c, 2 % flat at 50 m/s (it did until this date, for the other cars). A listener moving with the player is treated as standing still and all
  the movement as the other's, right to v/c squared.
- **Steps.** A game tells where a car is once a picture, and the sound card asks in blocks of its own. Between tellings a car's own speed carries its distance on, and what is told draws it there over 0.15 s: a car
  at 80 m/s flutters by 0.03 to 0.06 % (0.3 to 0.8 held from picture to picture; 0.02 moved smoothly). Where it was is looked up by the clock, not by a count of blocks: they are not all of one length, and taken so
  the pitch fluttered by 84 % on the short ones, a rattle whose own pitch fell and rose as the car went by (the owner, of the first film). Echoes: smoothed twice over 80 ms, 0.03 %.
- **A cut** from one camera to the next: the old place dies away over 30 ms while the new one comes up, and the car's velocity says where it was before, so the pitch is right at once.
- **Level** (`es::Broadcast`): each camera's microphone is turned up once for its distance from the road, as a crew sets it, so a car going by is as loud from any of them. Then the whole mix,
  the other cars with it, goes through a compressor, 3 to 1 about -16 dBFS at the usual volume (80 ms down, 1.2 s up, 24 dB up at most), and the limiter all sound passes. A car 100 m off is then some 7 dB under
  one 10 m off, not 20. **Priors**, all of them. (The first form, 0.4 of the distance given back, left it very quiet: the owner.)

### 7.5 Echoes off walls (`race/sim/EchoWalls`, `es::Echoes`, 2026-12-25)

- **Each building's face near the car is a mirror** (image sources, the textbook method of room acoustics): the car is heard again from as far behind the face as it is before it, 1/r down and r/c late, from that side, if the point it mirrors at lies on the face; past the corner it dies over the first Fresnel zone at 300 Hz.
  Two that face each other pass it to and fro, to the fourth time; the loudest eight are played. A car going by changes their pitch as it should, since the delay is followed and not switched.
- **What echoes**: the houses, hotel, pits, stands (4 m of them), tower, hangar and trucks, to 70 m, by their plans; and a street's or a speedway's concrete, 1.1 m high (a prior), which lets by what is long against it: below c d / (2 H²), half as much each octave.
- **Priors**: 0.85 of the pressure comes back each time (a tenth of the energy taken in, a fifth scattered). Studies of streets say that rough fronts scatter the sound and fill the street with it ([Thomas et al. 2013](https://doi.org/10.1121/1.4803878), read in a search's summary); no figure by pitch was found.
- **Measured**: 50 m/s through the Harbour, from behind the car, the echoes add 0.9 dB (0.4 to 1.6), so they lie some 6 dB under it; on the speedway 0.4. In a closed cabin 0.0: they come in through the body as the rest does, and the engine is a metre away. 2 us to find, under 2 % more of the sound's time.
- **The other cars** within 150 m of the ear have their two loudest, off the point where the angles in and out are the same, through the same delays (`EchoWalls::from`, `OtherCar::echoes`).
- Not in: trees, the ground, guard rails, the scattered part (a street's own ring).

## 8. Presets

| Engine | Exhaust | Why it's here |
|---|---|---|
| Inline-4 NA | 4-2-1 | the even, buzzy baseline |
| Flat-4 turbo | unequal headers | the boxer rumble, from geometry |
| Inline-6 | 6-1 | smooth, the 3rd-order character |
| V6 60° | dual | a common V |
| Cross-plane V8 | dual + H-pipe | the burble from uneven firing per bank |
| Flat-plane V8 | dual + X-pipe | the scream, from the same displacement |
| V12 | dual | the dense end |
| Single / V-twin | short pipe | stress tests for the timing logic |

Presets are data **[call]** (JSON, loaded in both builds; the web build embeds
them). The user can edit, save and load presets in the app.

## 9. Build order

The owner's rule: build the resonator chain, then add layers one at a time, from
the largest contributor down. Hear each layer solo through the chain, then in the
full mix.

0. **Skeleton.**
   - `engine_core`, `app` and `render` build natively and to wasm.
   - Silent vehicle sim, controls, meters.
   - Audio is a test tone, first on the audio thread in both builds.
1. **Network + combustion/exhaust** (§5, §6.1).
   - Analysis view and reference A/B (§10, §11).
   - Network tests (§12).
   - This is the first release (GOALS, "What the first release means").
2. **Intake** (§6.2).
3. **Turbo** (§6.3).
4. **Engine block** (§6.4).
5. **Driveline** (§6.5).
6. **Cabin listener** (§7).
7. **Cheap stage** (G6).
   - **First pass:** for each layer, replace the source with a cheaper source
     and compare.
   - **Second pass:** take the layer out of the network. Record it solo through
     the network across the parameter range, then fit a cheap model of its
     output (pipes become filters, and so on). The fitted model is parameterised
     by the engine specification. Compare A/B, and compare CPU.

## 10. The app

**Panels:**
- **Drive:** tachometer, speed, gear, boost, throttle, brake, clutch.
- **Engine editor** (§4.1).
- **Exhaust editor** (§5.2), shown as a simple pipe diagram with editable
  lengths.
- **Turbo editor.**
- **Car editor.**
- **Layer mixer:** per layer, mute / solo / accurate-or-cheap / level / CPU
  microseconds per block.
- **Analysis.**

**Analysis view:**
- A live spectrogram of the output, log frequency.
- An overlay of order lines: firing frequency and harmonics, half-orders, gear
  mesh lines for the engaged gear, turbo blade-pass.
- A spectrum slice.
- A reference lane (§11) beside it on the same axes.

**Recording:** record output to WAV, using a file dialog natively and a download
in the browser.

## 11. References and engine-state inference

**References.** A small, free set of recordings, gathered by situation, across
4, 6 and 8 cylinders (and a turbo):

| Situation | What it tells us |
|---|---|
| Dyno pull | full throttle, rpm rising: full load |
| Free rev in neutral | throttle snap with almost no load |
| Idle | steady, light load |
| Coasting in gear | throttle closed, rpm falling, engine braking |

- **Sources.** Freesound (with each licence checked), and videos with a visible
  tachometer used only for checking our inference.
- **Bookkeeping.** Each reference has a sidecar JSON: source URL, licence, car,
  engine layout, cylinder count, situation, microphone position.
- **Storage** **[call]**. Reference audio lives in `references/`, which is
  git-ignored. It is fetched by a script that reads the sidecars, which are
  committed. References are never bundled into a build. The browser build loads
  a reference by drag-and-drop from the user's own disk, so no licence travels
  with the build.
- **Paid multi-microphone packs** (separate exhaust, intake and engine-bay
  tracks) are the ideal data for separating layers. They are noted, but not
  used unless the owner chooses to buy one.
- **Synthetic data.** The synthetic Procedural Engine Sounds dataset
  (CC BY-NC, sample-accurate rpm and torque) may be used to test the rpm tracker
  only, never as a plausibility reference.

**Inference.**
- **RPM from audio.** For a four-stroke, the firing frequency is
  rpm × cylinders / 120. Track it with harmonic summation given the cylinder
  count, seeded by the situation.
- **Load.** Taken from the situation table, plus rpm slope in gear.
  Part-throttle is left unlabelled.
- **Layer attribution.** By order behaviour:
  - Exhaust sits at fixed firing orders.
  - Gear whine sits at tooth orders that change with gear.
  - Turbo has no fixed order and lags.
  - Valvetrain is impulsive at cam rate.

  These are compared with the model's solo layers.

**Where it runs.** **[call]** The analysis of references (rpm tracking, order
maps) is offline Python under `analysis/`. The app shows a reference's audio,
spectrogram and inferred rpm curve. In forced mode (§4.4) the app can follow
that rpm curve, so the model and the reference play the same state side by side.

## 12. Judging

Plausibility (G2) and the cheap tier's "95%" (G6) are judged two ways together:

- **Blind A/B rounds** in a small web page that shuffles pairs:
  model against reference at matched state for plausibility, and accurate
  against cheap for the 95%. They are built by `render`, from matched
  scripted drives (`analysis/make_round.py`).
- **Measurements** against the references, reported beside each round:
  - level of each firing order against rpm
  - spectral envelope at matched rpm and load
  - the levels of the half-orders that carry the uneven-firing character

The measurements explain a verdict; they don't overrule the blind rounds.

## 12a. Tests

All run through `render` or unit tests. None need a sound card.

- **Pipe tuning:** an open-closed pipe of a given length resonates at the
  predicted frequency, within a stated tolerance in cents **[builder]**, across
  temperatures.
- **Junctions:** reflection and transmission at an area step match the
  analytic coefficients.
- **Passivity:** with sources off after excitation, network energy never
  increases, swept over the presets.
- **Firing geometry:** computed firing angles match the known patterns for
  each preset (an even 180° I4; a cross-plane V8 with the per-bank uneven
  pattern; a flat-4 at 180°).
- **RPM tracker:** recovers rpm from model renders and from the synthetic
  dataset within a tolerance.
- **Real-time safety:** no allocation in `process()` (a counting allocator
  hook in a test build).
- **CPU:** `render` reports microseconds per block per layer, on a quiet
  machine, with the machine's load noted.

## 13. Builds

- **CMake throughout.** Dependencies are submodules under `extern/`; where those are missing, CMake fetches the same versions.
- **Audio, native:** an SDL3 audio stream on its own thread. **In a browser:** an Emscripten Wasm Audio Worklet; controls and meters cross
  through shared memory, lock-free. That needs a cross-origin isolated page (the COOP and COEP headers); GitHub Pages can't send them, so the
  site's lab page adds them with a service worker.
- **Starting audio:** a browser starts no sound before a click.
