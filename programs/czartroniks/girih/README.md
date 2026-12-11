# Girih

Islamic star patterns: each tile's contact angle rides a wave, opening thin stars into fat rosettes.

**P12 (Angle):** the angle at which the pattern's lines leave each tile edge. At 0 the stars are thin and sharp with long crossing straps; around 80% the straps lie along the tile edges; at 100% the stars open into fat rosettes.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Scale | 0–100% | Tile size, from many small tiles to a few large ones. Zooms about the screen centre. |
| K2 | Shape | 0–100% | Width of the straps, from hairlines to broad bands. |
| K3 | Depth | 0–100% | How far the travelling wave swings each tile's angle. At 0 every tile matches; turned up, stars on one side of the wave stay sharp while those on the other open into rosettes. |
| K4 | Rate | -100–100 | Speed and direction of the wave. Still at the centre; faster towards either end, from one cycle a minute up to two cycles a second. |
| K5 | Colour | 1–16 | Chooses one of 16 colour palettes. |
| K6 | Camera | 0–100% | How strongly the picture turns each tile's angle, so bright parts of the picture show as fatter stars. Each tile holds one value and stays rigid. At 0 only the wave moves the tiles. |
| S7 | Wave | Smooth / Snap | Smooth sweeps the tiles through the wave continuously. Snap makes them hold, then flip quickly. |
| S8 | Field | Linear / Radial | Linear sweeps the wave diagonally across the screen. Radial sends it out in rings from the centre. |
| S9 | Lattice | Square / Octagon | Square tiles give four-pointed stars and crosses. Octagon gives octagons and small squares with eight-pointed stars. |
| S10 | Look | Lines / Filled | Lines draws only the coloured straps on the ground. Filled colours the stars, the field between them and the straps. |
| S11 | Source | Video / Osc | Video lets the input picture turn the tiles; Osc uses a built-in drifting pattern instead. |
| P12 | Angle | 0–100% | Base angle of the pattern, from thin sharp stars to fat rosettes. |

## Presets

Eight Stars, Lattice Lines, Ripple Rosette, Snap Tiles, Hairline Screen, Picture Stars.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 36 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
