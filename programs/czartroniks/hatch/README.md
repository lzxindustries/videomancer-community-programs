# Hatch

LeWitt's lines in four directions: square panels, each one combination of vertical, horizontal and diagonal hatching.

**P12 (Layers):** how many line directions each panel shows. At 0 every panel has a single direction; in the middle each panel shows its own combination from LeWitt's catalogue; at 100% all four directions run everywhere as one continuous eight-pointed lattice. Panels change one at a time along the way.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | X | -100–100% | Pans the grid of panels left and right; the lines themselves stay put. |
| K2 | Y | -100–100% | Pans the grid of panels up and down. |
| K3 | Scale | 0–100% | Spacing of the lines, from fine to wide. |
| K4 | Panel | 0–100% | Size of the panels, from about 16 across the screen to one panel filling it. |
| K5 | Drift | -100–100% | Slides the lattice of lines behind the still panels, one way or the other. Still at the centre; faster towards either end. |
| K6 | Camera | 0–100% | How strongly the picture sets the hatching: bright areas get more and heavier lines, so the subject appears as a cross-hatched portrait. At 0 the catalogue is clean. |
| S7 | Glide | Off / On | On eases the knobs smoothly to new settings. Off follows them directly. |
| S8 | Form | Grid / Frames | Grid lays the combinations out in square panels. Frames nests them as square frames round a centre point. |
| S9 | Tone | Grey / Ink | Grey draws white lines on black. Ink draws black lines on white, like a drawing on paper. |
| S10 | Weight | Bold / Fine | Bold draws thick lines. Fine draws thin hairlines. |
| S11 | Source | Video / Osc | Video lets the input picture set the hatching; Osc uses a built-in drifting pattern of diamonds instead. |
| P12 | Layers | 0–100% | Line directions per panel, from one to LeWitt's combinations to all four everywhere. |

## Presets

Catalogue, Quilt, Frames, Wall Drawing, Lattice, Portrait.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 24 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
