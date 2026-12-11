# Menger

An endless zoom into the Sierpinski carpet: square holes of every size in flat greys, four rules, the camera opening the lace.

**P12 (Depth):** how many generations of holes are drawn. At 0 only the largest holes show, with the next generation opening as the zoom goes on; at 100% four generations down to holes a few pixels wide: the full lace.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | X | -100–100% | Moves the zoom point left and right; the carpet slides with it. |
| K2 | Y | -100–100% | Moves the zoom point up and down. |
| K3 | Scale | 0–100% | Scrubs the zoom by hand, across about two generations of the fractal. |
| K4 | Rule | Carpet / Vicsek / Cross / Dust | The fractal rule. Carpet removes each centre square, Vicsek keeps the centre and corners, Cross keeps the centre and edges (plus signs), Dust keeps the corners (Cantor dust). |
| K5 | Drift | -100–100% | The endless zoom: in to the right of centre, out to the left, still at the centre. Faster towards the ends. |
| K6 | Camera | 0–100% | How strongly the picture shows through. Bright areas of the picture open square windows in the finest cells, so the subject appears as a halftone made of the carpet's own squares. At 0 the carpet is clean. |
| S7 | Glide | Off / On | On eases the knobs smoothly to new settings. Off follows them directly. |
| S8 | Nest | Flat / Nest | Flat fills every hole with one flat grey. Nest continues the carpet inside every hole, inverted. |
| S9 | Tone | Grey / Ink | Grey shows a black carpet with holes in shades of grey. Ink shows a white carpet with black holes. |
| S10 | Weight | Bold / Fine | Bold fills the holes. Fine draws a thin line inside the edge of each hole: a line drawing of the carpet. |
| S11 | Source | Video / Osc | Video lets the input picture open the windows; Osc uses a built-in drifting lattice of diamonds instead. |
| P12 | Depth | 0–100% | Number of generations drawn, from the largest holes only to the full fine lace. |

## Presets

Carpet, Vicsek Lace, Cantor Dust, Nested Ink, Line Drawing, One Hole.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 20 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
