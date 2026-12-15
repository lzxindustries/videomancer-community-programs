# Tomogram

A moving plane cut through the Menger sponge family: crystalline lace of stars, squares and triangles.

**P12 (Depth):** the recursion depth: at 0% only the two largest levels of holes appear, bold triangles and diamonds on plain matter; sliding up fades in each finer level in turn until, at 100%, the lace reaches down to the single pixel.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Mode | Sponge / Tetra / Octa / Cross / Dust / Snow / Vicsek / Lattice | Picks the fractal solid being sliced: Sponge, Tetra, Octa, Cross, Dust, Snow, Vicsek or Lattice, each cutting into its own lace of shapes. |
| K2 | Slice | 0–100% | Moves the cutting plane through the solid, so holes open, split, merge and close as you sweep it. |
| K3 | Tilt | 0–100% | Tilts the cutting plane, from square carpet patterns at 0% to triangles and six-pointed stars at 100%. |
| K4 | Zoom | 0–100% | Zooms into the solid up to 27 times; finer levels of holes fade in as you go deeper. |
| K5 | Cut | 0–100% | Sizes the holes: low settings shrink them to small islands in solid matter, the centre gives the classic solid, and high settings swell and merge them until the lace thins. |
| K6 | Camera | 0–100% | How strongly the input picture moves the cut: areas darker than average open the holes and brighter areas close them, so the subject appears in the lace. At 0% you see the clean fractal. |
| S7 | Render | Solid / Lines | Solid fills each region with a flat tone by hole size, with dark hairlines; Lines shows only the glowing edges of every level on a dark ground. |
| S8 | Light | Flat / Relief | Relief carves the slab, with holes darker the deeper they go, shadows on their inner walls and lit rims; Flat leaves it flat. |
| S9 | Invert | Solid / Void | Solid lights the matter and colours the holes; Void darkens the matter and lights the holes in pastels. |
| S10 | Palette | Mineral / Thermal | Mineral uses cool grey matter with a deep mineral colour for each level; Thermal uses a navy ground with levels from cream to dark red. |
| S11 | Source | Video / Osc | Video moves the cut from the live input; Osc uses a built-in drifting diamond pattern instead. |
| P12 | Depth | 0–100% | How many levels of holes are drawn, from bold triangles and diamonds on plain matter to lace fine enough to reach the single pixel. |

## Presets

Sponge Scan, Hexagram, Carpet, Tetra Glow, Snow Lines, Deep Zoom, Vicsek Ember, Lattice Heat.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 24 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
