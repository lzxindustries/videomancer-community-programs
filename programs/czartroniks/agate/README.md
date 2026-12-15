# Agate

Paper marbling and cut agate: the H and V ramps cross-modulate through four octaves into a banded colouriser.

**P12 (Stir):** how deeply the bands are stirred. At 0% they are straight ruled stripes; around the middle they wave; at 100% they are folded over and over into fine marbling.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Scale | 0–100% | Size of the swirls, from one giant swirl at 0% to a field of small ones at 100%. |
| K2 | Lean | -100–100 | Left: the bands are combed sideways and lie down. Right: they stand up as pillars with flame-like edges. Centre: both at once. |
| K3 | Detail | 0–100% | How much fine combing rides on the big swirls, from smooth swirls at 0% to tight, detailed combing at 100%. |
| K4 | Speed | -100–100 | Speed of the flowing stone; the big swirls and the fine combs drift at their own rates and directions. Left of centre reverses it, centre freezes it. |
| K5 | Colour | 0–100% | Which part of the banded palette the stone uses: blues, creams and ambers at 0%, through rusts, maroons and teals, to teal, black and blue at 100%. |
| K6 | Camera | 0–100% | How strongly the brightness of the picture pushes the bands aside, stirring the subject into the stone. 0% shows the plain stone. |
| S7 | Shape | Round / Angular | Round: curved swirls. Angular: zig-zag chevrons. |
| S8 | Bookmatch | Off / On | On mirrors the stone left and right, like a split slab opened like a book. |
| S9 | Veins | Off / On | On draws a vein along every band edge, pale between dark bands and dark between light ones. |
| S10 | Colours | Stone / Neon | Stone: blue, teal, cream, amber, rust, maroon and white. Neon: violet, hot pink, yellow, green, cyan and blue on black. |
| S11 | Source | Video / Osc | Video: the input picture is stirred into the stone. Osc: a built-in drifting diamond pattern is used instead. |
| P12 | Stir | 0–100% | From straight ruled bands at 0% through waves to deep folded marbling at 100%. |

## Presets

Agate, Split Stone, Suminagashi, Neon Comb, Ruled, Deep Fold.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 40 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
