# Latent

Every frame is plain static. The camera picture is only in how the static moves: freeze it and it is gone.

**P12 (Vanish):** how much of the picture leaves the frame: at 0% the camera shows under moving grain, at 100% every frame is only static and the picture lives in the motion.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Grain | 0–100% | How large the static clumps get, from even fine static to fine static gathered in clumps of several sizes. |
| K2 | Code | Depth / Compass / Hue / Streams | What sets the motion. Depth: brightness is speed. Compass: brightness is direction. Hue: colour is direction and its strength is speed. Streams: everything flows one way and brightness is how much of it holds together. |
| K3 | Levels | 2–16 | How many sheets of static the picture is split into, from 2 to 16 (in Hue: 4, 8 or 16 directions). |
| K4 | Angle | 0–360 | The direction the static travels, round the full circle. |
| K5 | Speed | -100–100% | Speed and direction of the flow; the centre stops it. |
| K6 | Depth | 0–100% | Camera strength: how far the picture pulls the sheets apart. At 0% all the static drifts together and the picture is gone. |
| S7 | Motion | Drift / Rock | Drift keeps every sheet sliding; Rock swings each sheet back and forth about its place. |
| S8 | Dots | Static / Stars | Static draws black and white dashes; Stars draws scattered bright points on black. |
| S9 | Colour | Blind / Tinted | Blind is pure black and white; Tinted keeps the camera's colour under the dashes. |
| S10 | Way | Fore / Back | Fore and Back swap which way bright and dark parts move. |
| S11 | Source | Video / Osc | Video moves the static with the live input; Osc uses a built-in pattern of slow coloured diagonal bands instead. |
| P12 | Vanish | 0–100% | How much of the picture leaves the frame: at 0% the camera shows under moving grain, at 100% every frame is only static and the picture lives in the motion. |

## Presets

Init, Ghost, Stencil, Terraces, Compass, Colour Wheel, Boil, Star Relief.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 36 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
