# Lightcone

A string plucked at the top of the screen, each scan line its next instant. The picture is its mass.

**P12 (Mass):** how heavy the picture makes the string: a perfect lattice at 0%, the subject ringing in tight bands at 100%. In Mirror it sets how much of the picture becomes wall.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Pluck | 0–100% | How many plucks run across the top edge, from about 6 to 64; more plucks weave a finer diamond lattice. |
| K2 | Edges | 0–100% | How hard the picture's edges pluck the string as the scan passes them, so outlines throw their own rays. |
| K3 | Lattice | 0–100% | Pluck height, from a faint weave to bold gold, black and blue diamonds. |
| K4 | Vacuum | 0–100% | Mass everywhere, picture or not: the whole lattice rings in level bands. |
| K5 | Drift | -100–100% | Slides the plucks sideways, either way; the centre holds them still. |
| K6 | Camera | 0–100% | Camera strength: how much the picture weighs on the string. At 0% you get the plain lattice. |
| S7 | Look | Glow / Ink | Glow shades the waves smoothly; Ink draws them at full brightness or black. |
| S8 | Walls | Soft / Mirror | Soft lets the picture slow the waves; Mirror turns bright parts into solid walls that reflect them. |
| S9 | Colour | Warm-Cool / White | Warm-Cool tints crests gold and troughs blue; White draws them in grey. |
| S10 | Heavy | Bright / Dark | Chooses which tones are heavy: the bright parts of the picture or the dark parts. |
| S11 | Source | Video / Osc | Video weighs the string with the live input; Osc uses a built-in pattern of slow diagonal bands instead. |
| P12 | Mass | 0–100% | How heavy the picture makes the string: a perfect lattice at 0%, the subject ringing in tight bands at 100%. In Mirror it sets how much of the picture becomes wall. |

## Presets

Init, Perfect Lattice, Argyle Drift, Tight Bands, Mirrors, Edge Song, Woodcut, Topography.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 36 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
