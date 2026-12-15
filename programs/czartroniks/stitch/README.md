# Stitch

Curve stitching: straight lines whose crowding draws four parabolas round a clear centre. Every edge is straight.

**P12 (Span):** the span of the pins in each corner: at 0% a small dense star sits in a field of big checks, at 50% the classic curved diamond of clear black is ringed by the weave, and at 100% a wide clear centre opens with the weave crowded into a ring that radiates to the screen edges. In Cross it moves the fans from a small star through an infinite cross to arms that split apart.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | X | -100–100% | Moves the figure's centre left and right. |
| K2 | Y | -100–100% | Moves the figure's centre up and down. |
| K3 | Scale | 0–100% | Size of the stitched square, from a compact figure to one that spreads past the screen edges. |
| K4 | Pins | 8 / 12 / 16 / 24 | How many threads are strung in each quarter: 8, 12, 16 or 24. Fewer threads give a bolder, coarser weave. |
| K5 | Drift | -100–100% | Sweeps every thread around its curve so the lines run off one side and come back from the other while the curves stay put. The centre position holds it still; either side turns the threads in opposite directions, faster toward the ends. |
| K6 | Camera | 0–100% | How much the input picture lightens the weave beneath its bright areas, block by block (in Ink it flips black and white there). At 0% you see the clean figure; at 100% the subject reads clearly. |
| S7 | Glide | Off / On | On: knob moves ease smoothly into place. Off: the picture follows the knobs immediately. |
| S8 | Form | Corners / Cross | Corners stitches four parabolas around a clear centre; Cross draws a four-armed star of hyperbolic fans. |
| S9 | Tone | Grey / Ink | Grey fills the regions between the threads with four flat tones from black to white; Ink makes it pure black and white. |
| S10 | Weight | Bold / Fine | Bold fills the regions between the threads; Fine draws each thread as a thin white line, the classic string-art drawing, glowing where the threads crowd. |
| S11 | Source | Video / Osc | Video lightens the weave from the live input; Osc uses a built-in drifting diamond pattern instead. |
| P12 | Span | 0–100% | How far each corner's pins span. Low gives a small dense star in a field of big checks, the centre gives the classic curved diamond, and high opens a wide clear centre ringed by the weave. |

## Presets

Sewing Card, Thread, Checkerboard, Void, Hyperboloid, Star Field.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 20 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
