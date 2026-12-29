# chalkwalk-enginesound -- Principles

> Draft, taken from the principles of the game it was written in (accepted 2026-12-19). Cited as PRINCIPLES §N.

## North star

What you hear comes from what the engine is, not from tuning to taste.

## The gate

1. **Does it come from the engine or a source?** Passes: the behaviour follows from the specification and the physics, with any number cited to a
   published source or a measurement, or marked as a prior with the reason (§2). Fails: a constant that only makes one engine or one recording come
   out right (A2).
2. **Does it hold the budget?** Passes: no dropouts (A3), and its cost measured per block. Fails: over budget with no plan, or not measured.
3. **Can it be checked?** Passes: a test, a measurement against a reference, or a blind round says whether it worked. Fails: only "it sounds better".

## Principles

1. **Specification first.** The sound follows from what the engine is (G1, G3).
2. **Sources first.** Published figures and measurements before anything else; never tuned by ear (A2). What has no source is marked a prior.
3. **The full model is the yardstick.** The fast one is fitted to it and judged blind against it; the full one is never trimmed to match (G6).
4. **Measure, then judge blind.** Numbers against references first; blind rounds decide between versions that both measure well (G7).
5. **Real time is sacred.** Nothing on the audio thread allocates, locks or waits (A3).
