# Lissajous

A Lissajous scope figure rescanned as a raster: it turns, detunes and glows in colouriser bands.

**P12 (Detune):** detunes the two oscillators: at 0% the ratio is locked and the figure only turns, low settings make it breathe slowly open and closed, and at 100% it tumbles quickly through the whole family of Lissajous shapes without ever falling apart.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | A | 1–8 | How many lobes the figure has across, from 1 to 8. Whole numbers click into place and close the figure; in-between settings open it so it tumbles. |
| K2 | B | 1–8 | How many lobes the figure has top to bottom, from 1 to 8, with the same click at each whole number. |
| K3 | Glow | 0–100% | The glow around the figure, from a tight orange halo on black to a dozen thin rainbow bands filling every cell. |
| K4 | Speed | -100–100 | Turns the figure as if in 3-D. The centre holds it still; either side turns it one way or the other, faster toward the ends. |
| K5 | Colour | -100–100 | Rotates the colour bands so a different colour sits on the figure: orange at the centre, violet and blue to the left, green and yellow to the right. |
| K6 | Camera | 0–100% | How far the input picture bends the figure's strands, from a clean figure at 0% to a bold tangle pulled hard through the picture at 100%. |
| S7 | Shaper | Arcsine / Linear | Arcsine draws the true Lissajous figure in a square; Linear spreads it into a lattice of diamonds over the whole screen. |
| S8 | Twin | Off / On | On adds the figure's mirror twin in cyan with a dark edge, so the cells between them become facets. |
| S9 | Frame | Square / Wide | Square keeps the figure in a square in the middle of the screen; Wide stretches it to fill the screen. |
| S10 | Look | Bands / Line | Bands fills the screen with the colour bands; Line shows the figure alone on black with a soft bloom. |
| S11 | Source | Video / Osc | Video bends the figure from the live input; Osc uses a built-in drifting pattern instead, so the figure billows like a flag. |
| P12 | Detune | 0–100% | Detunes the two oscillators, from a locked figure that only turns to one that tumbles through the whole family of shapes. |

## Presets

Three Two, Scope, Wire Solid, Tumble, Diamond Lattice, Neon Weave.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 36 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
