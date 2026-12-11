# Trine

Triangles within triangles: nested-triangle lattice or an endless Sierpinski zoom. Turn the nests to hexagons.

**P12 (Turn):** reshapes every nested ring (and every gasket hole): a triangle at 0%, a hexagon at 50% and a triangle turned the other way at 100%, so the stars become a honeycomb and then a star lattice again.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | X | -100–100% | Nest: slides the lattice left or right. Gasket: moves the point the zoom heads for. |
| K2 | Y | -100–100% | Nest: slides the lattice up or down. Gasket: moves the point the zoom heads for. |
| K3 | Scale | 0–100% | Size of the lattice cells (Nest) or of the whole gasket (Gasket). |
| K4 | Depth | 1 / 2 / 3 / 4 / 5 / 6 / 7 / 8 / 9 / 10 / 11 / 12 | Nest: 1 to 12 bands in every triangle. Gasket: how many levels of holes are drawn before the deeper ones fade to grey. |
| K5 | Drift | -100–100% | Nest: bands stream into (right) or out of (left) every triangle. Gasket: an endless zoom into (right) or out of (left) the triangle. Centre holds it still. |
| K6 | Camera | 0–100% | How strongly the picture shows: in Nest it bends the bands around the subject, in Gasket bright areas eat into the white lace like a halftone. 0% shows the clean pattern. |
| S7 | Glide | Off / On | On eases the knobs and slider smoothly to their new settings; Off makes them act instantly. |
| S8 | Form | Nest / Gasket | Nest: a lattice of nested triangles that interlock into stars. Gasket: the Sierpinski triangle on an endless zoom. |
| S9 | Tone | Grey / Ink | Grey: grey steps. Ink: black and white. |
| S10 | Weight | Bold / Fine | Bold: filled bands and triangles. Fine: outlines along every edge. |
| S11 | Source | Video / Osc | Video: the pattern follows the input picture. Osc: it follows a built-in drifting triangle pattern instead. |
| P12 | Turn | 0–100% | Cuts every triangle into a hexagon at 50% and a turned triangle at 100%. |

## Presets

Tridim, Honeycomb, Star Lattice, Op Nest, Sierpinski, Lace.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 40 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
