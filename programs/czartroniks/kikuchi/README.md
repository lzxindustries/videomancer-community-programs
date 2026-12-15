# Kikuchi

A crystal's diffraction bands: 25 rotated window keys sum to leaded-glass panes, stars at its symmetry axes.

**P12 (Order):** how many of the crystal's 25 bands are drawn, each opening from nothing in turn. At 0 only the three main bands show; at 100% all 25 cross the screen in a dense pane of leaded glass.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Tilt X | -29–29deg | Tips the crystal forward or back, sliding every star up or down. |
| K2 | Tilt Y | -29–29deg | Tips the crystal sideways, sliding every star left or right. |
| K3 | Voltage | 0–100% | Band width: low gives wide glass bands tiling the screen, high a fine hairline web. |
| K4 | Speed | -100–100 | Speed and direction at which the crystal spins. Still at the centre; faster towards either end. A gentle wobble keeps the stars moving either way. |
| K5 | Length | 0–100% | Viewing distance. Short gives a wide view with many small stars; long gives one big star and its ribbons. |
| K6 | Camera | 0–100% | How strongly the picture adds its tones under the bands, outlined and coloured like the glass panes, so the subject appears beneath the web. At 0 the crystal is clean. |
| S7 | Draw | Bands / Lines | Bands fills the panes with colour. Lines shows only the leading, as bright wire on a navy ground. |
| S8 | Lattice | Cubic / Hexagonal | Cubic gives stars of six, eight and twelve points. Hexagonal gives a twelve-point star. |
| S9 | Colourizer | Hot / Cold | Hot colours the bands indigo, magenta and orange. Cold colours them blue, cyan and pink. |
| S10 | Film | Positive / Negative | Positive shows glowing bands on dark. Negative shows them as ink on beige paper. |
| S11 | Source | Video / Osc | Video puts the input picture under the bands; Osc uses a built-in drifting pattern of terraced diamonds instead. |
| P12 | Order | 0–100% | Number of bands drawn, from the three main bands to all 25. |

## Presets

Kikuchi, Leaded Glass, Hairline Web, Hex Star, Blueprint, Terraces.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 20 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
