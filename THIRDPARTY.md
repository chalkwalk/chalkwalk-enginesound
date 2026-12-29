# Third-party components

The library is MIT. A component is added here in the change that makes the code depend on it.

| Component | Used by | Licence |
|---|---|---|
| nlohmann/json 3.11.3 (`extern/json`: its one header, unaltered; the whole repository is 176 MB) | presets (`chalkwalk::enginesound`) | MIT |
| SDL 3.2.30 (`extern/SDL`) | the sound device, the lab | zlib |
| Dear ImGui 1.91.9b (`extern/imgui`) | the lab | MIT |
| doctest 2.4.11 (`extern/doctest`) | the tests | MIT |

`chalkwalk::enginesound_direct` depends on none of them.

**Recordings.** No recorded sound is in this repository or in what it plays. `references/*.json` describe free recordings from
Freesound (CC0 or CC-BY, the author named in each) that the model was measured against; `analysis/fetch_refs.py` downloads them.
The names of cars in those files say what was recorded. The engines in `presets/` are generic, and copy no particular car.

**Sources.** The papers and measurements behind each part are cited where they are used, in `DESIGN.md` and in the code.
