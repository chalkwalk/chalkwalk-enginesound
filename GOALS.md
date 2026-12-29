# chalkwalk-enginesound -- Goals

> Draft, taken from the goals of the game it was written in; the ids are that game's, so some are missing.

A library for games and instruments that need an engine's sound without recordings, and a lab for anyone curious why a V8 burbles.

## Goals

- **G1 -- Specified, not sampled.** The sound comes from a specification and the driving state.
- **G2 -- Diverse and plausible.** Different engines sound recognisably different, and each like a real engine of its kind.
- **G3 -- One state drives everything.** Throttle, clutch, gear, crank, load, shaft and turbo speeds drive every layer.
- **G4 -- The full model is a coupled resonator network.** Each source enters where it enters the car.
- **G5 -- Listen to each layer three ways.** Solo through the network, muted, and in the mix.
- **G6 -- Accurate first, then cheap.** The fast model is fitted to the full one.
- **G7 -- Measured against real engines, judged blind.**
- **G8 -- Drivable live**, native and in a browser.
- **G9 -- Cost is visible.** CPU per layer, measured and shown.

## Non-goals (could do, chooses not to)

- **N2 -- Tyres, road and wind in the lab.** They mask what is calibrated there. The library has them, for a game.
- **N4 -- Matching a specific named car exactly.**
- **N5 -- Full 3D or CFD acoustics.** 1D waveguides and lumped elements are the ceiling.

## Anti-goals (would make it worse even if asked)

- **A1 -- Sample playback or granular loops in the output.**
- **A2 -- Unexplained tuning.** A sound that works only because of a constant the specification can't explain.
- **A3 -- Audio that glitches when the rest is busy.**
