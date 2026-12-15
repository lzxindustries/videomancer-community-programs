# Cartouche

Nested rounded rectangles in grey steps, streaming outward. The slider rounds the corners; video bends the bands.

**P12 (Round):** how the corners round off. At 0 every band is a square-cornered rectangle, like Albers' nested squares; at 50% the bands are sharp near the middle and grow rounder outward; at 100% the middle is a fat oval and the bands soon become near circles.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | X | -100–100% | Moves the figure's centre left and right, up to a screen width either way. |
| K2 | Y | -100–100% | Moves the figure's centre up and down, up to a screen height either way. |
| K3 | Scale | 0–100% | Band width, from many fine bands to a few wide ones. |
| K4 | Core | 0–100% | Shape of the core rectangle, changing smoothly from a horizontal line through a wide rectangle and a square to a vertical line. |
| K5 | Drift | -100–100% | Streams the bands outward (up) or inward (down), faster towards either end. Still at the centre. |
| K6 | Camera | 0–100% | How strongly the picture bends the bands: they bulge round bright areas, so the subject appears as contour-like bulges. At 0 the figure is clean. |
| S7 | Glide | Off / On | On eases the knobs smoothly to new settings. Off follows them directly. |
| S8 | Pair | Single / Pair | Single draws one figure. Pair adds a second copy turned 90 degrees and streaming the other way, woven into a plaid (Grey) or a moire (Ink). |
| S9 | Tone | Grey / Ink | Grey steps the bands through black, dark grey, light grey and white. Ink alternates black and white bands. |
| S10 | Weight | Bold / Fine | Bold draws equal bands. Fine draws a thin line on every band edge, like an engraving. |
| S11 | Source | Video / Osc | Video lets the input picture bend the bands; Osc uses a built-in drifting diamond pattern instead. |
| P12 | Round | 0–100% | Corner rounding, from square-cornered rectangles to near circles. |

## Presets

Cartouche, Albers, Ripple, Engraving, Lattice, Pill.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 40 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
