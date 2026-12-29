# Contributing

The library is MIT; contributions are accepted on those terms.

1. Read `PRINCIPLES.md`, and the gate at its top. "It sounds better" is not enough: bring a source, a measurement or a blind comparison.
2. Read other projects for ideas and sources, then write from the source. Don't translate their code or copy their constants.
3. For a change to how an engine sounds, open an issue first. For fixes, just open the pull request.

    git clone --recurse-submodules https://github.com/chalkwalk/chalkwalk-enginesound
    cmake -B build && cmake --build build -j4
    ctest --test-dir build --output-on-failure

If you change the engine model or a preset, fit the fast sounds again: `es-render --preset presets/X.json --direct presets/direct/X.esd`.
