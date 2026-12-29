---
sidebar_position: 6
title: Rendering to a file
---

# Rendering to a file

```bash
es-render --preset presets/v8_crossplane.json --drive drives/through_gears.json --out out.wav
```

| Option | |
|---|---|
| `--csv FILE` | the engine's state through the drive |
| `--forced-rpm-curve FILE` | follow a recording's engine speed instead of driving |
| `--listener bay` | from the engine bay |
| `--solo LAYER` | one part alone |
| `--cpu` | what each part costs |
| `--direct FILE` | make the fast model's table |

A drive is a list of moments: time, throttle, gear, clutch. `drives/` has five.
