# chalkwalk-enginesound -- notes for agents

Engine sound from geometry, C++17. Read `PRINCIPLES.md`, `GOALS.md`, `DESIGN.md` (cited as `DESIGN §N`), then `ROADMAP.md`.

## Layout

- `engine_core/`: the model, no SDL. `Synth.h` is the real-time entry point; `Direct.h` the fast model, which must link alone.
- `io/`: WAV. `render/`: `es-render`, offline. `device/`: the sound card or the browser's worklet. `app/`: `es-app`, the lab.
- `presets/`, `presets/direct/` (fitted, by `es-render --direct`), `drives/`, `references/` (descriptions only; the audio is git-ignored).
- `tests/`: doctest. `analysis/`: Python, and its tests (they need `es-render` built).

## Commands

    cmake -B build && cmake --build build -j4 && ctest --test-dir build
    python3 -m unittest discover -s analysis
    emcmake cmake -B build-web && cmake --build build-web -j4      # the lab in a browser

## Rules

- Nothing on the audio thread allocates, locks or does I/O (`test_synth.cpp` counts `operator new` during `process`). Configurations are built off
  it (`Synth::pollConfig`) and swapped through an atomic pointer with a 50 ms crossfade. State crosses threads through `TripleBuffer`, one reader each.
- Each cylinder has an explicit bank (0/1) and crank pin angle in degrees; TDC is where crank = rot·(boreAxis − pin). Firing angles are derived, never
  stored; bank labels must agree with that convention.
- Tests use band energies and ratios, not exact samples.
- After changing a preset or the engine model, fit `presets/direct/` again.
