# Quasi

Quasicrystal interference: 3 to 8 plane waves as contour bands. Tiles flip in place; video bends them.

**P12 (Symmetry):** the number of interfering waves, from 3 to 8. 0% is a plain honeycomb, 20% four-fold, 40% Penrose-like ten-fold rosettes (default), and on up to sixteen-fold rosettes at 100%. Between the whole numbers the lattice shears smoothly from one symmetry into the next.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Scale | 0–100% | Size of the pattern, from fine, dense rosettes to a few big ones. |
| K2 | Shape | 0–100% | Number of colour bands: two-tone at 0%, a few bold bands by default, a dense contour map at 100%. |
| K3 | Depth | 0–100% | How much the waves shift against each other as they move. 0% is a still, perfectly symmetric pattern; higher settings make the tiles flip and rearrange more. |
| K4 | Rate | -100–100 | Speed of the motion; left of centre runs it the other way, centre holds it still. From about a minute per cycle to two cycles a second. |
| K5 | Colour | Ink / Paper / Bauhaus / Vega / Outrun / Ultra / Ocean / Ice / Moss / Citrus / Terra / Ember / Gold / Candy / Mint / Plum | Picks one of 16 colour schemes for the bands (or for the lines on the ground colour in Lines). |
| K6 | Camera | 0–100% | How strongly the brightness of the picture lifts the pattern, so the bands widen and bend around the subject. 0% shows the clean pattern. |
| S7 | Wave | Smooth / Angular | Smooth: round rosettes. Angular: straight-edged polygon tiles. |
| S8 | Field | Phason / Drift | Phason: the tiles dissolve and re-form in place. Drift: the whole pattern glides steadily across the screen. |
| S9 | Look | Fill / Lines | Fill: flat colour bands. Lines: contour lines alone on the ground colour. |
| S10 | Spin | Off / On | On slowly turns the whole pattern about the centre (one turn in about 100 seconds); Off returns it upright. |
| S11 | Source | Video / Osc | Video: the input picture bends the bands. Osc: a built-in drifting diamond pattern does instead. |
| P12 | Symmetry | 3–8 | Symmetry of the pattern, from a three-wave honeycomb at 0% through Penrose-like rosettes to sixteen-fold rosettes at 100%. |

## Presets

Penrose, Honeycomb, Ammann, Girih, Contours, Octagram.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 36 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
