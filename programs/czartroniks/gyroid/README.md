# Gyroid

Crystal lattices cut on four planes like stacked paper: 8 surfaces, two interlocking networks, shadows, bands.

**P12 (Fill):** how much of the crystal is solid: low settings leave scattered pieces floating on the dark ground, the middle gives the classic struts, and high settings fill out two solid networks pierced by wells.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Mode | Gyroid / Primitive / Diamond / I-WP / Pinwheel / Hex / Checker / Quasi | Picks the crystal surface: Gyroid, Primitive, Diamond, I-WP, Pinwheel (a twisting weave), Hex (rods), Checker or Quasi (a quasicrystal that never repeats). |
| K2 | Scale | 0–100% | Size of the crystal cell, from fine lace to large sweeping struts. |
| K3 | Axis | 0–100% | The direction you look into the crystal, walking through four classic viewing axes so the cut shows squares, diagonals or three-fold patterns. |
| K4 | Turn | 0–360deg | Rotates the lattice on the screen through a full turn. |
| K5 | Light | 0–100% | Embosses the sheets: from flat cut paper at 0% to every sheet lit on one side and shaded on the other. |
| K6 | Camera | 0–100% | How strongly the input picture shapes the lattice: bright areas close the gaps and grow one network, dark areas grow the other, so the subject is drawn by the two networks. |
| S7 | Network | Double / Single | Double shows both interlocking networks in two colours; Single shows one network on its own. |
| S8 | Bands | On / Off | On adds contour bands inside every sheet; Off leaves the sheets plain. |
| S9 | Wave | Sine / Facet | Sine gives rounded, flowing surfaces; Facet gives straight-edged, crystalline cuts. |
| S10 | Palette | Ember+Ice / Rose+Moss | Colour pairs for the two networks: Ember+Ice (orange and cyan) or Rose+Moss. |
| S11 | Source | Video / Osc | Video shapes the lattice from the live input; Osc uses a built-in drifting pattern instead. |
| P12 | Fill | 0–100% | How solid the lattice is, from scattered pieces through struts to two solid networks pierced by wells. |

## Presets

Gyroid, Schwarz P, Diamond Facet, Halftone, Quasi Rose, Pinwheel Plain, Wells, Lit Checker.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 44 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
