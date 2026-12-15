# Crystallite

Voronoi search of drifting points: glass, cracks and facets; the camera as a stained-glass mosaic.

**P12 (Shatter):** how finely the glass is broken. At 0% the screen holds a handful of great plates; raising the slider shatters them into more and smaller pieces, until at 100% it is a fine grain.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Mode | Glass / Cracks / Facets / Cones / Cells / Plates / Inlay / Shatter | Picks the drawing style: Glass (tinted plates in glowing outlines), Cracks (bright cracks on dark), Facets (a cut-gem mosaic under a turning light), Cones (rings rippling out in every plate), Cells (membranes around a nucleus), Plates (bevelled tiles with dark grout), Inlay (alternate solid and glass plates) or Shatter (neon cracks with echo lines moving outward). |
| K2 | Jitter | 0–100% | How far the points sit off a regular grid, from a perfect square grid at 0% to a fully random mosaic at 100%. |
| K3 | Grain | -100–100 | Stretches the plates: tall columns like basalt to the left, square at the centre, wide rows to the right. |
| K4 | Line | 0–100% | Width of the lines between plates; at 100% the plates shrink to islands. |
| K5 | Drift | 0–100% | How far and fast the points orbit, from still at 0% to churning at 100%. More drift also makes the layout more regular. |
| K6 | Camera | 0–100% | How much each plate takes its brightness from the picture, making a stained-glass mosaic of the subject. 0% gives random tones. |
| S7 | Metric | Euclid / Manhattan | Euclid: straight-sided polygon plates. Manhattan: stepped, diamond-cornered plates. |
| S8 | Lattice | Square / Offset | Square: points scattered on a square grid. Offset: a plain honeycomb. |
| S9 | Halo | Off / On | On fills every plate with a glow of the line colour: glowing pillows in Ember, shaded tiles in Glaze. |
| S10 | Palette | Glaze / Ember | Glaze: ceramic glazes with dark lead lines. Ember: neon on near-black. |
| S11 | Source | Video / Osc | Video: the input picture lights the plates. Osc: a built-in moving pattern does instead. |
| P12 | Shatter | 0–100% | Size of the plates, from a handful of great plates at 0% to fine grain at 100%. |

## Presets

Glass, Neon Shatter, Basalt, Enamel, Facet Gems, Honeycomb, Bevel Tiles, Cone Field.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 44 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
