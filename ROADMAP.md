# Roadmap

Open work only.

- [ ] Windows and macOS: they build and pass their tests (2026-12-28); somebody to hear one.
- [ ] A stable public API: which headers are promised, and a version number that means it.
- [ ] Intake-side reference recordings: the intake above 1.6 kHz is unchecked.

## Engine model ideas from engine-sim (ange-yaghi/engine-sim, MIT; reviewed 2026-12-18)
Crank speed ripple, and burn length by rpm with MBT phasing, are in (DESIGN §6.1). Each of these needs references to calibrate (A2):
- [ ] Burn rate and completeness from load, residuals and mixture (figures tying burn length to manifold pressure or residual fraction).
- [ ] Spark retard where engines run it (idle reserve, knock-limited full load).
- [ ] Starter: a constant 0.6 x peak torque now, firing at 450 rpm; a DC motor's torque falling with speed, compression pulses while cranking. No source found for cranking speed.

## Calibrate combustion/exhaust against references
- [ ] Re-measured 2026-12-18 late (V8 vs Dodge hold,:
      500–630 Hz now within 2–6 dB; dips remain at 800 Hz–1 kHz (−12 to −15) and 200–250 Hz
      (−15 to −19). Earlier: 500–800 Hz 17–27 dB low, cascaded chamber
      transmission loss. Try perforated through-tubes and baffles inside chambered mufflers
      (DESIGN §5.5,.
- [ ] 2–5 kHz too strong at the tailpipe (13–18 dB earlier, +4 to +9 re-measured): bypass too transparent or packing
      too weak. Needs a second tailpipe reference with a known muffler before fitting.
- [ ] V12: find a clean V12 reference (the Murciélago clip is ambiguous) and judge the kHz "jet" element.
- [ ] Cylinder-to-cylinder differences: a fixed 2% charge trim per cylinder is in
      (2026-12-19, `CombustionParams::cylinderTrim`), but moves the i4's half and odd
      orders by ≤1 dB; the Rover's are 5–10 dB above the model's at 2000–3000 rpm
      (orders re the firing order: ref −16…−20, model −22…−28). Other sources to weigh:
      intake runner length differences, the exhaust manifold's unequal primaries, the
      bay listener's distance to each cylinder.
- [ ] Muffler packing as an exhaust-spec parameter instead of a per-type constant.
- [ ] Judge rounds `i4-free-rev-v2` and `v8-tailpipe-hold-v1` (blind comparisons, made by `analysis/make_round.py`).
- [ ] Wave steepening with the two directions interacting (DESIGN §5.6): the present one is off.
- [ ] (Not the gas temperature: see Afterfire.) The V12 and the flat-plane V8 are still louder at light throttle than at full at some speeds (5 dB at 50 km/h, 3 at 100, chase
      view): a harmonic on a pipe resonance. Averaged over the revs the V12 dips 2.7 dB(A) at half load, and each engine needs its own published cam timing (only the V10 and the flat-plane V8 have one).
- [ ] Check overrun level: fuel cut is 4.7 dB below WOT over 500 Hz–5 kHz (6.9 dB without packing absorption: the
      fired/unfired difference lives mostly above a few kHz). Below that, piston pumping and the overrun backflow pulse
      dominate both. Compare with a coasting recording; suspect the blowdown pulse is too weak against displacement flow.
      Measured 2026-12-19 on the free revs (rising vs falling, 500 Hz–5 kHz): both references
      are about as loud falling as rising (−9 to +2 dB), the model 4–13 dB quieter falling.
      Throttle state unknown in both; needs a coasting recording with a throttle log.
- [ ] References still missing: a dyno pull, a coasting run, a turbo car's exhaust. Hand rpm curves
      for the V8 references the tracker can't follow (strong half orders).

## Afterfire and pops (combustion/exhaust)
The physical model is in (DESIGN §6.1.1; docs/COMPLETED.md, "Afterfire"). Open:
- [ ] Exhaust gas temperature against `ExhaustHeat.h`'s measured table: right at 0.85 load, but up to 400 K too hot at light load. Tried
      2026-12-25: residual gas warming the charge and taking the fuel's room, a quarter
      of the heat to the walls by Woschni's exponents, and cooling in the port bring it within 50 K from 0.3 to 0.55 load below 5000 rpm (then 115-150 K cool at 0.85).
      Taken out again: light throttle is hardly quieter against full (0.5-1 dB on the V12 and i4, the wrong way elsewhere), so
      its loudness has another cause (the flow back through the valve at a low cylinder pressure is the suspect), and the pops
      die, their priors having been set with the hotter gas. Do it together with the pops' priors, against a recording.
- [ ] Judge the priors (wall film X and tau, rich misfire φ 2, dilution misfire, burn
      lengthening exponent, flame speed 10 m/s, flame life 5 ms, mixing half) against a
      recording with audible pops: a carburetted V8 lift-off, a crackle-map supercar.
      The carburettor case may pop too often (~80/s for 0.5 s after a lift).
- [ ] Exhaust leaks letting air in; how fast a flame runs down a pipe (10 m/s, a prior, makes a bang no louder than the engine).

- [ ] Listen: render lift-offs of the muscle car (carburettor) and the supercar
      (crackle map) for a blind round against the old placeholder.

## Intake layer (DESIGN §6.2)
- [ ] The owner's "metallic rustle between the revs": the intake runners' quarter-wave
      modes ring with Q ≈ 300 at idle (wall loss only); narrow peaks 23 dB over the local
      level against ≤8 dB in the Rover's idle gaps.
      Add the plenum's 3D behaviour above its cross mode and the ports' extra losses, from
      sources, then re-measure with. (Searched 2026-12-23: no measured damping of a runner or plenum found.)
- [ ] Calibrate the intake: against the Rover engine bay it now overshoots 60–100 Hz by
      7–11 dB (the airbox Helmholtz, ~60 Hz with default sizes) and is still 6–13 dB short
      above 1.6 kHz. Needs an intake-side reference (snorkel or under-bonnet recording)
      before any size changes.
- [ ] Manifold pressure from throttle angle and engine flow (mean-value model). Done in
      part (2026-12-18): the fill and empty rate now follows the plenum volume and engine
      flow (tau = 120 V / (eta_v Vd rpm)); the steady pressure is still the throttle map,
      pending a throttle body's flow area against angle.
- [ ] Cheap tier: the intake costs as much as the exhaust (200–360 µs per 256-sample
      block). Measured 2026-12-19: not pow() (a series in its place saved nothing); on the
      V12 the intake network's tick is ~260 of 360 µs, the per-cylinder valve loop ~100.
      Candidates: cache the junction ports' constant R/Y terms (recomputed with divisions
      every step), or run the intake network without oversampling.

## The direct sound model (G6; DESIGN §9 step 7, §6.10)
Whole engines, for the other cars, are done. For the player's car in a browser:
- [ ] Its transients (shifts, a crackle map's lift-off and the blow-off valve are in): single bangs instead of swelling noise, a road car's rev limiter, turbo whine by the shaft's own speed (the table has it at the steady boost of each load).
- [ ] The cabin and the structure: tables per layer, so that each goes through its own path to the ear.
- [ ] The scattered part of an echo, a street's own ring (the mirrored part is in, for every car: DESIGN §7.5).
- [ ] Each layer against the full one: spectra, CPU, then blind rounds; the player's car only where nobody can tell.

## Turbo layer (DESIGN §6.3)
- [ ] More turbo references: a blow-off valve and surge flutter on a real car (none found
      under CC0/CC-BY yet), and spool on the road. The Supra dyno clip (CC0) gave the
      whine's pitch, jitter and tone-to-broadband ratio only.
- [ ] Whine on lift-off: on the Supra the tone vanishes within ~0.1 s of the throttle
      closing; ours falls with the compressor's work over ~0.2 s. Check on a second clip.
- [ ] Wastegate flutter; a recirculating blow-off valve option (vents into the intake).
- [ ] Twin-scroll and twin turbos: today one shaft model, with a turbine restriction on
      each exhaust chain.
- [ ] The supercharger (DESIGN §6.16; on the V6 coupe and the muscle coupe): a measured level for its whine; its gears and belt; an intercooler.

## Engine block layer (DESIGN §6.4)
- [ ] The block is calibrated on one four at one speed and load (DESIGN §6.4); check other speeds, full load and bigger engines, and fill
      its gap at 500 Hz. The engine bay against the Rover above 1.6 kHz again, now that the knocks are in.
- [ ] (No measured level found for these or the next line's, 2026-12-25, three searches: left out until one is.) Timing chain or belt whine; piston slap when cold; bearing knock only as a fault option.
- [ ] Accessories on the front-end belt: alternator whine (pulley ratio x crank), power-steering and A/C, cooling fan.
- [ ] Heat shields and muffler shell: rattles and shell radiation, excited by exhaust pulses.

## Driveline layer (DESIGN §6.5)
- [ ] Clutch engagement judder; differential hum; the box's way into the cabin through its mounts; other cars' boxes. The owner's ear on DESIGN §6.15.

## Cabin listener (DESIGN §7)
- [ ] The engine's way in is still the windows' curve (§7), not the bulkhead's; a source for either path.
- [ ] Structure (§6.9): a source for the body's Pa/N; kerbs' teeth; the electric car's motors and gears; rocking couples; body booms.
- [ ] Each car's own cabin: windows that open, thinner glass in the supercar, a stripped rally car, its real modes.

