# Sliver

Long pointed wedges of light crossing the frame, each turning at its own rate. Spread the points; video lays a mosaic.

**P12 (Spread):** how far the wedges' points move apart. At 0 every point sits on one spot, a pinwheel of blades fanning out from it; at 50% the points spread out with the wedges pointing back across the frame; at 100% they become broad crossing shards, some points leaving the screen.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | X | -100–100% | Moves the gathering point, where the wedges meet and wheel round, left and right. |
| K2 | Y | -100–100% | Moves the gathering point up and down. |
| K3 | Scale | 0–100% | How wide the wedges open, from thin needles to broad wedges. There is always a mix of narrow and wide ones. |
| K4 | Count | 2 / 3 / 4 / 5 / 6 | Number of wedges, from 2 to 6. |
| K5 | Drift | -100–100% | Speed and direction at which the wedges wheel round, each at its own rate, some one way and some the other. Still at the centre; faster towards either end. |
| K6 | Camera | 0–100% | How strongly the picture lays grey tones under the wedges, so the subject appears as a mosaic of triangles. At 0 the figure is clean. |
| S7 | Glide | Off / On | On eases the knobs smoothly to new settings. Off follows them directly. |
| S8 | Form | Wedge / Bowtie | Wedge draws single wedges. Bowtie mirrors each wedge through its point, making hourglasses. |
| S9 | Tone | Grey / Ink | Grey draws each wedge as a translucent film of light, so crossings get lighter. Ink shows them in black and white, each crossing inverting the last. |
| S10 | Weight | Bold / Fine | Bold fills the wedges. Fine draws only their two edges as lines meeting at the point. |
| S11 | Source | Video / Osc | Video lets the input picture lay the tones; Osc uses a built-in drifting diamond pattern instead. |
| P12 | Spread | 0–100% | Spreads the wedges' points, from a pinwheel to broad crossing shards. |

## Presets

Searchlights, Pinwheel, Herrera, Needles, Proun, Hourglass.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 20 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
