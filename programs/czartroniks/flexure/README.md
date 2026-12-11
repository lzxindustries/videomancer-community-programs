# Flexure

Riley's Movement in Squares: a black and white checkerboard folding over a rolling edge. Video dissolves the squares.

**P12 (Compress):** how hard the squares are compressed into each fold: at 0% it is a plain checkerboard with a faint ripple, at 50% the classic Riley fold, and at 100% the squares are crushed one by one into a grey seam at every fold while the far side opens into wide slabs.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | X | -100–100% | Moves the fold left and right across the screen. |
| K2 | Y | -100–100% | With Axes on Columns it pans the rows up and down; with Both it moves the horizontal fold up and down. |
| K3 | Period | 0–100% | Size of the squares, from a fine checkerboard to large squares. |
| K4 | Folds | 0–100% | How many folds run across the screen, from half a fold to five. |
| K5 | Drift | -100–100% | Rolls the fold across the checkerboard so the squares slide through it. The centre holds it still; either side rolls it one way or the other, faster toward the ends. |
| K6 | Camera | 0–100% | How strongly the input picture breaks the black squares into dot screens where it is bright, so the subject reads as solid checker against a dissolving ground. At 0% you see the clean checkerboard. |
| S7 | Glide | Off / On | On: knob moves ease smoothly into place. Off: the picture follows the knobs immediately. |
| S8 | Axes | Columns / Both | Columns folds the board left to right only; Both folds the rows too, giving a pillow shape. |
| S9 | Profile | Sine / Cylinder | Sine folds the sheet away over an edge; Cylinder wraps it round a drum, the squares widest in the middle and crushed at its sides. |
| S10 | Weight | Bold / Fine | Bold draws the black and white checkerboard; Fine draws only the bending grid lines, white on black. |
| S11 | Source | Video / Osc | Video sets the dot screen from the live input; Osc uses a built-in drifting diamond pattern instead. |
| P12 | Compress | 0–100% | How hard the squares are compressed into the fold, from a plain checkerboard with a faint ripple to squares crushed into grey seams with wide slabs between. |

## Presets

Movement, Pillow, Drum, Graph Paper, Snap Shut, Ripple.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 28 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
