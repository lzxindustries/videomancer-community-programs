# Metamorph

Escher metamorphosis: a checkerboard whose edges bend until the squares interlock as creatures.

**P12 (Morph):** how far the squares have turned into creatures: at 0% it is a checkerboard whose edges only rock a little as the wave passes, and toward 100% every tile becomes a hooked figure locked deep into its neighbours, the wave pushing them to the edge of folding.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Scale | 0–100% | Size of the tiles, from a fine board of many small tiles to a few large ones. |
| K2 | Shape | 0–100% | The shape the tile edges bend into, morphing smoothly through S-curves, bird-like hooks, zigzag pinwheels and jigsaw knobs. |
| K3 | Depth | 0–100% | How far the travelling wave swings the tiles between squares and creatures. |
| K4 | Rate | -100–100 | Speed and direction of the travelling wave. The centre holds it still; either side runs it from a slow minute-long cycle up to two cycles a second. |
| K5 | Colour | Ink / Paper / Bauhaus / Vega / Outrun / Ultra / Ocean / Ice / Moss / Citrus / Terra / Ember / Gold / Candy / Mint / Plum | Picks one of 16 colour palettes for the two tile colours and the outline. |
| K6 | Camera | 0–100% | How far the input picture deepens the interlock, so tiles turn into creatures where the picture is bright. At 0% only the wave changes them. |
| S7 | Wave | Smooth / Snap | Smooth carries the change in a gentle wave; Snap holds zones of plain squares and zones of creatures, flipping quickly between them. |
| S8 | Field | Linear / Radial | Linear sweeps the metamorphosis across the screen; Radial spreads it in diamond rings from the centre. |
| S9 | Outline | Off / On | On draws an accent-colour line along every tile edge. |
| S10 | Detail | Off / On | On draws an inner echo outline and an eye inside every tile, bending with it so the tiles read as creatures. |
| S11 | Source | Video / Osc | Video shapes the tiles from the live input; Osc uses a built-in drifting diamond pattern instead. |
| P12 | Morph | 0–100% | How far the squares have turned into creatures, from a plain checkerboard at 0% to deeply interlocking hooked figures at 100%. |

## Presets

Metamorphosis, Day and Night, Pinwheels, Jigsaw Pond, Ripple Tiles, Deep Interlock.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 44 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
