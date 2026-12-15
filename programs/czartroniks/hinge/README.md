# Hinge

Squares hinged at their corners open into rhombic holes. The slider turns them; video breaks them into a halftone.

**P12 (Open):** turns the hinged squares. At 0% the sheet is closed, at 50% it is a checkerboard of squares and equal square holes, and at 100% it closes again with every square turned a quarter; on the way the sheet swells and the holes open and shut.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | X | -100–100% | Slides the lattice left or right, up to one and a half squares either way. |
| K2 | Y | -100–100% | Slides the lattice up or down, up to one and a half squares either way. |
| K3 | Scale | 0–100% | Size of the squares, from a fine mesh to a few big squares across the screen. |
| K4 | Nest | 1–6 | Puts 1 to 6 nested square bands inside every square; 1 is solid. |
| K5 | Drift | -100–100% | Sets the sheet gliding diagonally, faster toward either end, and streams the nested bands into the squares (right) or out of them (left). Centre holds it still. |
| K6 | Camera | 0–100% | How strongly the picture breaks the sheet into a halftone of small squares. 0% shows the clean pattern. |
| S7 | Glide | Off / On | On eases the knobs and slider smoothly to their new settings; Off makes them act instantly. |
| S8 | Turn | Hinged / Pinwheel | Hinged: alternate squares turn opposite ways and pointed rhombic holes open. Pinwheel: every square turns the same way, leaving small tilted square holes. |
| S9 | Tone | Grey / Ink | Grey: white and light-grey squares on black. Ink: pure black and white. |
| S10 | Weight | Bold / Fine | Bold: filled squares, and bright areas of the picture shrink them. Fine: outlines of the squares and their bands, with dots that grow in bright areas. |
| S11 | Source | Video / Osc | Video: the halftone follows the input picture. Osc: it follows a built-in drifting triangle pattern instead. |
| P12 | Open | 0–100% | Turns the squares from a closed sheet through a checkerboard of holes at 50% to closed again a quarter turn later. |

## Presets

Hinge, Checker, Pythagoras, Nested, Wireframe, Lace.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 24 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
