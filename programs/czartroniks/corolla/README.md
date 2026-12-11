# Corolla

Translucent discs on a hex or square lattice overlap into the Flower of Life in stepped greys; video swells the discs.

**P12 (Bloom):** the size of the discs against their spacing. At 0 they are separate dots in three greys; they grow into touching coins, white and grey hexagons and interlocking rings; around 70% (a detent) they form the Flower of Life exactly; at 100% they overlap into a dense lace.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | X | -100–100% | Pans the lattice left and right. |
| K2 | Y | -100–100% | Pans the lattice up and down. |
| K3 | Scale | 0–100% | Lattice size, from many small discs to a few large ones. |
| K4 | Oval | 0–100% | Stretches the discs sideways into ovals, so the petals stretch and lean as the lattice turns. Round at 0. |
| K5 | Drift | -100–100% | Speed and direction at which the lattice glides along its rows and slowly turns. Still at the centre; faster towards either end. |
| K6 | Camera | 0–100% | How strongly the picture sizes the discs: areas brighter than average swell them, darker areas shrink them, so the subject appears in the lace. At 0 the pattern is clean. |
| S7 | Glide | Off / On | On eases the knobs smoothly to new settings. Off follows them directly. |
| S8 | Lattice | Hex / Square | Hex places the discs on a triangular lattice: the Flower of Life. Square places them on a square grid for the four-petal Japanese shippo pattern. |
| S9 | Tone | Grey / Ink | Grey layers the discs as translucent films in four stepped greys. Ink shows the overlaps as a black-and-white checker of petals. |
| S10 | Weight | Bold / Fine | Bold fills the discs. Fine draws each circle as a ring, like a compass drawing. |
| S11 | Source | Video / Osc | Video lets the input picture size the discs; Osc uses a built-in drifting pattern instead. |
| P12 | Bloom | 0–100% | Disc size, from separate dots through the Flower of Life to dense lace. |

## Presets

Flower of Life, Kissing Coins, Shippo, Compass, Lace, Woven Ovals.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 32 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
