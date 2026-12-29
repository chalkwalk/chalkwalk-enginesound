---
sidebar_position: 5
title: Many engines at once
---

# Many engines at once

The full model of one engine is affordable; eight are not. `es/Direct.h` plays a table made from the full model: at each speed and load, the strength of
each half order, and the noise that is left. It links alone, with no other library.

```bash
es-render --preset presets/i6.json --direct presets/direct/i6.esd
```

```cpp
es::OtherCars cars(48000.f);
cars.setTable(0, es::DirectTable::read("i6.esd"));

es::OtherCarsState state;
es::OtherCar& c = state.car[0];
c.x = -20; c.y = 3;            // from the listener: metres ahead, and to the left
c.rpm = 4000; c.load = 0.9f; c.speed = 30;
c.running = c.on = true;
cars.write(state);             // the game's thread, each frame
cars.process(left, right, n);  // the sound thread
```

Up to eight cars. Distance, the Doppler shift and the air's loss of highs come with it. Make the tables again after changing an engine.
