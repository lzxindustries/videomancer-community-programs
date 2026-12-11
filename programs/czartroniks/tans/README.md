# Tans

The seven tangram pieces in flat greys, gliding and turning from figure to figure. Scatter them; video tints them.

**P12 (Scatter):** scatters the pieces: at 0% they form the assembled figure, and sliding up sends every piece gliding to its own place in a composed arrangement, turning and growing as it goes, until at 100% the seven pieces spread large across the whole screen, overlapping in lighter films. The figure cycle keeps moving them even at the top.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | X | -100–100% | Moves the figure left and right. |
| K2 | Y | -100–100% | Moves the figure up and down. |
| K3 | Scale | 0–100% | Size of the figure, from under half to more than twice its normal size. |
| K4 | Figure | Square / Cat / House / Boat / Swan / Fish / Arrow / Pyramid | Which figure the pieces form (or start the cycle from): Square, Cat, House, Boat, Swan, Fish, Arrow or Pyramid. |
| K5 | Drift | -100–100% | Runs the cycle of figures: each one holds for a moment, then the pieces glide and turn into the next. Either side of the centre runs the cycle forwards or backwards, faster toward the ends; the centre holds the current figure. |
| K6 | Camera | 0–100% | How strongly the input picture shades the pieces, so the subject shows as a mosaic of greys cut out by the tans. At 0% each piece keeps its own flat grey. |
| S7 | Glide | Off / On | On: knob moves ease smoothly into place. Off: the picture follows the knobs immediately. |
| S8 | Form | Single / Mirror | Single shows one figure; Mirror folds the screen at its centre so two figures face each other. |
| S9 | Tone | Grey / Ink | Grey gives each piece its own flat grey; Ink makes every piece white, overlaps cancelling to black. |
| S10 | Weight | Bold / Fine | Bold draws filled pieces; Fine draws only their outlines in light grey. |
| S11 | Source | Video / Osc | Video shades the pieces from the live input; Osc uses a built-in drifting diamond pattern instead. |
| P12 | Scatter | 0–100% | Scatters the pieces: 0% is the assembled figure, and sliding up sends the seven pieces turning and growing across the screen, overlapping in lighter films. |

## Presets

Tangram, Totem, Lissitzky, Blueprint, Cut Paper, Still Life.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 28 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
