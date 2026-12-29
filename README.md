# chalkwalk-enginesound

The sound of an engine worked out from its geometry: bore, stroke, firing order, pipe lengths, silencers, turbo. Nothing
is sampled. C++17.

| Target | What it is |
|---|---|
| `chalkwalk::enginesound` | The full model: every pipe a waveguide, in real time (`es/Synth.h`). |
| `chalkwalk::enginesound_direct` | A fast model fitted to the full one, for many engines at once (`es/Direct.h`). No dependencies. |
| `chalkwalk::enginesound_audio` | Plays a `Synth` on the sound card or in a browser's audio worklet. SDL3. |

`es-app` is a lab to try it in: pick an engine, change its parts, drive it, watch the spectrogram. `es-render` renders a
scripted drive to a WAV and fits the fast model.

    git clone --recurse-submodules https://github.com/chalkwalk/chalkwalk-enginesound
    cmake -B build && cmake --build build -j4
    build/app/es-app
    build/render/es-render --preset presets/v8_crossplane.json --drive drives/through_gears.json --out out.wav
    build/render/es-render --preset presets/i6.json --direct presets/direct/i6.esd     # its fast sound
    ctest --test-dir build

Inside another CMake project, `add_subdirectory` it: only the libraries are built, and `ENGINESOUND_BUILD_AUDIO=ON` adds the
sound device.

Written for the racing game Cold Intake. MIT (`LICENSE`); what it uses is in `THIRDPARTY.md`, how it works and where its figures come from in
`DESIGN.md`. Built and tested on Linux, Windows and macOS, and in Chrome; nobody has listened to it on Windows or macOS yet.
