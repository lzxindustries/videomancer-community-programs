# Cassini

Cassini ovals about two foci: rings, the lemniscate, ovals streaming outward; or two drifting ring targets.

**P12 (Spread):** pulls the two foci apart. At 0% they sit together and the bands are plain concentric rings; as they separate the rings pinch into peanuts and a figure-eight; at 100% the foci are near the screen edges and a huge figure-eight spans the screen.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | X | -100–100% | Moves the pair of foci left or right, up to about a screen width either way. |
| K2 | Y | -100–100% | Moves the pair of foci up or down, up to about a screen height either way. |
| K3 | Scale | 0–100% | How tightly the bands are packed, from a few wide bands to many fine ones. |
| K4 | Angle | -90–90 | Tilts the line through the two foci from -90 to +90 degrees; centre is horizontal. |
| K5 | Drift | -100–100% | Bands stream out of the foci (right of centre) or into them (left), faster toward either end. Centre holds them still. |
| K6 | Camera | 0–100% | How strongly the brightness of the picture bends the bands around the subject. 0% shows the clean figure. |
| S7 | Glide | Off / On | On eases the knobs and slider smoothly to their new settings; Off makes them act instantly. |
| S8 | Family | Cassini / Targets | Cassini: ovals around both foci, pinching into a figure-eight. Targets: two ring targets, one on each focus, drifting against each other. |
| S9 | Tone | Grey / Ink | Grey: grey steps (in Targets, translucent rings that add up). Ink: black and white (in Targets, a checkerboard where the rings cross). |
| S10 | Weight | Bold / Fine | Bold: filled bands. Fine: thin lines on the band edges. |
| S11 | Source | Video / Osc | Video: the input picture bends the bands. Osc: a built-in drifting diamond pattern does instead. |
| P12 | Spread | 0–100% | Distance between the two foci, from concentric rings at 0% to a huge figure-eight across the screen at 100%. |

## Presets

Lemniscate, Field Plate, Checkerboard, Wide Foci, Graph Paper, Zoom Rings.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 28 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
