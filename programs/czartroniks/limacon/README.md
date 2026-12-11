# Limacon

The cardioid as an envelope of circles: discs through one pole roll round a base circle in stepped greys or a lace.

**P12 (Pole):** moves the point the discs all pass through: at 0% it sits near the centre and the discs form a rosette of petals, a little past the middle the classic heart-shaped cardioid appears with its cusp, and at 100% the outline grows an inner loop. In Nephroid it reshapes the discs from two crescents of beads through the nephroid to a central lens.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | X | -100–100% | Moves the figure left and right. |
| K2 | Y | -100–100% | Moves the figure up and down. |
| K3 | Scale | 0–100% | Size of the figure, from small to larger than the screen is tall. |
| K4 | Count | 8 / 12 / 16 / 24 | How many discs build the figure: 8, 12, 16 or 24. Fewer discs give a bolder, more open shape. |
| K5 | Drift | -100–100% | Rolls the discs round the circle so the lace circulates inside the outline, while the outline itself turns slowly the other way. The centre holds it still; either side runs it in opposite directions, faster toward the ends. |
| K6 | Camera | 0–100% | How strongly the input picture shrinks the discs where it is bright, so the subject is carved through the lace as a silhouette. At 0% you see the clean figure. |
| S7 | Glide | Off / On | On: knob moves ease smoothly into place. Off: the picture follows the knobs immediately. |
| S8 | Form | Cardioid / Nephroid | Cardioid draws discs that all pass through one point, forming a heart shape; Nephroid draws discs touching a line through the centre, forming a kidney-shaped curve. |
| S9 | Tone | Grey / Ink | Grey shades the overlapping discs in stepped greys; Ink makes a black and white lace of crescents. |
| S10 | Weight | Bold / Fine | Bold draws filled discs; Fine draws each circle as a thin ring, like a textbook drawing, with the outline glowing where the rings crowd. |
| S11 | Source | Video / Osc | Video shrinks the discs from the live input; Osc uses a built-in drifting pattern instead, buckling the figure into a moving four-leaf shape. |
| P12 | Pole | 0–100% | Moves the point the discs pass through, from a petal rosette through the heart-shaped cardioid (a little past the middle) to a shape with an inner loop. |

## Presets

Cardioid, Rosette, Inner Loop, Nephroid, Textbook, Lens.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 24 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
