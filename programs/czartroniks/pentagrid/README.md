# Pentagrid

Quasi-crystal stars from 3 to 8 fans of straight bands, each drifting its own way. Fan opens a barcode into the lattice.

**P12 (Fan):** the angle between the band families. At 0% all the bands are parallel, a barcode whose bars beat against each other; at 50% they fan into the star lattice (default); at 100% they close into a regular lattice again. In between come pointed harlequins and sheared lattices with long moiré. Small detents at 0, 50 and 100% make those three pictures exact.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | X | -100–100% | Slides the whole lattice left or right; this is also the point the bands fan around. |
| K2 | Y | -100–100% | Slides the whole lattice up or down. |
| K3 | Scale | 0–100% | Width of the bands, from fine to broad; the lattice zooms about its centre point. |
| K4 | Order | 3 / 4 / 5 / 6 / 7 / 8 | Number of band families, 3 to 8: 3 gives triangles and hexagons, 4 squares and octagon stars, 5 the Penrose stars (default), 6 to 8 finer stars. |
| K5 | Drift | -100–100% | Each family of bands streams its own way at its own speed, so the stars form, dissolve and re-form elsewhere. Left and right of centre run it in opposite directions; centre holds it still. |
| K6 | Camera | 0–100% | How strongly bright parts of the picture thin the gaps between bands (or thicken the lines in Fine), so the subject shows as a mass of the pattern. 0% shows the clean lattice. |
| S7 | Glide | Off / On | On eases the knobs and slider smoothly to their new settings; Off makes them act instantly. |
| S8 | Step | Flat / Stairs | Flat: plain two-level bands. Stairs: each band becomes a staircase, so the lattice turns into a terraced relief of stacked blocks. |
| S9 | Tone | Grey / Ink | Grey: flat grey steps by how many bands overlap. Ink: pure black and white, the bands alternating where they cross. |
| S10 | Weight | Bold / Fine | Bold: bands and gaps of equal width. Fine: thin lines; in Grey each line is a translucent film, so crossings get brighter. |
| S11 | Source | Video / Osc | Video: the input picture thins the bands. Osc: a built-in drifting diamond pattern does instead. |
| P12 | Fan | 0–100% | Angle between the band families: parallel barcode bars at 0%, the star lattice at 50%, a regular lattice again at 100%. |

## Presets

Penrose, Barcode, Harlequin, Kagome Ink, Girih Lines, Terraces.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 20 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
