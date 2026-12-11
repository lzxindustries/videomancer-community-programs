# Droste

Escher's Print Gallery: square frames holding a copy of themselves, wound into an endless zooming spiral.

**P12 (Twist):** how much smaller each copy is than the one around it. At 0 the frames are tight and nearly concentric, in many small copies; at 50% each copy is a quarter the size; at 100% one huge copy fills each turn and wide square arms sweep off the screen.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | X | -100–100% | Moves the spiral's centre left and right, as far as a screen past the edge. |
| K2 | Y | -100–100% | Moves the spiral's centre up and down. |
| K3 | Period | 3 / 4 / 5 / 6 / 7 / 8 / 9 / 10 / 11 / 12 / 13 / 14 / 15 / 16 / 17 / 18 | How many frames each copy holds, from 3 to 18. |
| K4 | Arms | 1 / 2 / 3 / 4 / 6 | How many copies one turn round the centre passes through: 1, 2, 3, 4 or 6. More arms interleave more square spirals. |
| K5 | Drift | -100–100% | The endless zoom: in (frames flow out of the centre) or out, faster towards either end. Still at the centre. |
| K6 | Camera | 0–100% | How strongly the picture bends the frames: bright areas push them outward along the spiral, so the subject shows as a bulge in the pattern. At 0 the spiral is clean. |
| S7 | Glide | Off / On | On eases the knobs smoothly to new settings. Off follows them directly. |
| S8 | Motif | Frames / Checker | Frames draws the square frames. Checker crosses them with straight rays for a whirling spiral checkerboard. |
| S9 | Frame | Square / Round | Square frames, or Round circles that turn into a hypnotic log spiral. |
| S10 | Weight | Bold / Fine | Bold draws equal black and white bands. Fine draws thin white lines on black. |
| S11 | Source | Video / Osc | Video lets the input picture bend the frames; Osc uses a built-in drifting diamond pattern instead. |
| P12 | Twist | 0–100% | Size step between copies, from tight concentric frames to one huge sweeping copy per turn. |

## Presets

Droste, Print Gallery, Path of Life, Round Whirl, Tight Frames, Six Arms.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 44 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
