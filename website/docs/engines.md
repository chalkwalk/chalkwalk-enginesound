---
sidebar_position: 4
title: Describing an engine
---

# Describing an engine

An engine is a JSON file. There are thirteen in `presets/`; the easiest start is a copy of the nearest. Lengths are in metres, angles in degrees.

```json
"engine": {
  "layout": "inline",
  "cylinders": 4,
  "crankPinDeg": [0, 180, 180, 0],
  "firingOrder": [1, 3, 4, 2],
  "bank": [0, 0, 0, 0],
  "bore": 0.086, "stroke": 0.086,
  "redlineRpm": 7000, "idleRpm": 850
}
```

**When each cylinder fires is worked out**, from the crank pins, the banks and the firing order. A cross-plane V8 differs from a flat-plane one in
its pins, and that is where the burble comes from.

**The exhaust** makes the most difference:

| Field | Values |
|---|---|
| `headers` | one pipe for each cylinder: `length`, `diameter` |
| `collector` | `all_into_one`, `four_two_one`, `per_bank` |
| `crossover` | `none`, `h_pipe`, `x_pipe` |
| `muffler` | `straight_through`, `chambered`, `turbo`, `none` |
| `outlets` | 1 or 2 |

Headers of unequal length on a flat four give its rumble. `turbo`, `car` (gears, mass) and `combustion` (how much one firing differs from the next)
follow the same pattern. An unknown word is reported with the place it stands.
