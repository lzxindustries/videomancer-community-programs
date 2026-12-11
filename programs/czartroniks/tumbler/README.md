# Tumbler

Tumbling-blocks cubes whose three tones rotate in a travelling wave, so the cubes tumble and invert.

**P12 (Flip):** how far each cube tumbles as the wave passes. At 0% the cubes stand still; raising the slider makes them turn further, flipping between standing out and hollow, until at 100% every cube runs through many tone steps each way.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Scale | 0–100% | Size of the cubes, from many small cubes to a few big ones. |
| K2 | Shape | 0–100% | Proportion of the cubes, from flat tiles to tall blocks; around the default the faces form regular hexagons. |
| K3 | Inset | 0–100% | Adds a framed panel inside every face; turning up widens the frame. 0% gives plain faces. |
| K4 | Rate | -100–100 | Speed of the wave that tumbles the cubes; left of centre runs it the other way, centre holds it still. From about a minute per cycle to two cycles a second. |
| K5 | Colour | 1–16 | Picks one of 16 colour schemes; three of its colours are the cube faces and the fourth is the edge line. |
| K6 | Camera | 0–100% | How strongly the brightness of the picture turns each cube, so the subject appears as a pattern of cube orientations. 0% leaves the cubes to the wave alone. |
| S7 | Wave | Smooth / Snap | Smooth: the cubes turn continuously as the wave passes. Snap: they rest, then flip quickly. |
| S8 | Field | Linear / Radial | Linear: the wave runs diagonally across the quilt. Radial: it spreads in rings from the centre cube. |
| S9 | Edges | Off / On | Off: thin black seams between the faces. On: wider edge lines in the accent colour. |
| S10 | Tone | Shaded / Three | Shaded: the faces blend smoothly between colours as they turn. Three: only three flat colours, so the cubes click from one arrangement to the next. |
| S11 | Source | Video / Osc | Video: the input picture turns the cubes. Osc: a built-in drifting diamond pattern does instead. |
| P12 | Flip | 0–100% | How far the cubes turn as the wave passes, from still cubes at 0% to every cube tumbling through many tone steps at 100%. |

## Presets

Tumbling Blocks, Necker Snap, Neon Ripple, Tall Blocks, Flat Tiles, Cube Picture.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 32 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
