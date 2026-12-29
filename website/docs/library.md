---
sidebar_position: 3
title: Using the library
---

# Using the library

```bash
git submodule add https://github.com/chalkwalk/chalkwalk-enginesound extern/enginesound
```

```cmake
add_subdirectory(extern/enginesound)
target_link_libraries(game PRIVATE chalkwalk::enginesound)
```

| Target | What it is |
|---|---|
| `chalkwalk::enginesound` | the full model, and the fast one with it |
| `chalkwalk::enginesound_direct` | the fast one alone; it depends on nothing |
| `chalkwalk::enginesound_audio` | plays a `Synth` through SDL3, or in a browser; needs `ENGINESOUND_BUILD_AUDIO=ON` |

Inside another project only the libraries are built. A dependency your project already has (SDL3, nlohmann/json) is used as it is.

## The full model

`es::Synth` is all a program needs. This is the heart of `examples/one_engine.cpp`:

```cpp
auto config = es::parseConfig(presetText, &error);
es::Synth synth(48000.f);
synth.requestConfig(std::make_shared<es::CarConfig>(*config));
synth.pollConfig();            // builds the engine: never on the sound thread

es::Controls c;
c.forced = true;               // this speed and load, whatever the car would do
c.forcedRpm = 4000.f;
c.forcedLoad = 0.9f;
synth.setControls(c);          // from the game's thread
synth.process(left, right, n); // on the sound thread
```

- `process` neither allocates nor waits. `setControls` and `readMeters` cross between threads safely, from one thread each.
- To change the engine, call `requestConfig`, and keep calling `pollConfig` now and then: it crosses over in 50 ms.
- Without `forced`, give `throttle`, `clutch` and `gear`, and the library's own simple car drives the engine. It can stall.
- **A game with its own car physics** sets `c.external = true` and gives the crank's speed in `externalRpm` and the road's in `externalSpeedMs`. The simple car then stands
  aside.

## In a browser

The page must be cross-origin isolated, for the memory shared with the sound thread. On a host that cannot send the headers, `web/isolate.js` adds them.
