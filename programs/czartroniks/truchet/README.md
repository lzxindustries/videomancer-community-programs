# Truchet

Truchet's split tiles laid out by his plates. Waves turn the tiles and the figure re-forms; the slider turns them ring by ring.

**P12 (Turn):** turns every tile's split line. At 0 the plate is shown as designed; at 50% every tile has made a quarter turn, giving the complementary figure; at 100% the figures form rings round the centre, each ring a different figure, with tiles caught mid-turn in between.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | X | -100–100% | Pans the tile grid left and right. |
| K2 | Y | -100–100% | Pans the tile grid up and down. |
| K3 | Scale | 0–100% | Tile size, from about 40 tiles across the screen down to about six. |
| K4 | Plate | Nested / Diamond / Zigzag / Chains / Star / Cross / Pinwheel / Windmill | Chooses one of eight tile layouts, each making a different large figure: Nested, Diamond, Zigzag, Chains, Star, Cross, Pinwheel, Windmill. A change sweeps across the screen as the tiles turn to the new layout. |
| K5 | Drift | -100–100% | Speed and direction of the waves of turning tiles. Still at the centre; faster towards either end. |
| K6 | Camera | 0–100% | How strongly the picture shows through. Each tile's triangles step lighter or darker with the picture, so the subject appears as a mosaic of triangles. At 0 the pattern is clean. |
| S7 | Glide | Off / On | On eases the knobs smoothly to new settings. Off follows them directly. |
| S8 | Split | Diagonal / Quarter | Diagonal splits each tile in two triangles. Quarter splits it along both diagonals into four, making hourglasses and bowties. |
| S9 | Tone | Grey / Ink | Grey shades the tiles like lit pyramids. Ink shows the pattern in pure black and white. |
| S10 | Weight | Bold / Fine | Bold fills the triangles. Fine draws only the split lines: a zigzag line drawing. |
| S11 | Source | Video / Osc | Video lets the input picture set the tones; Osc uses a built-in drifting pattern of light and dark diamonds instead. |
| P12 | Turn | 0–100% | Turns every tile, from the plate as designed through its complementary figure to rings of different figures. |

## Presets

Truchet, Ink Plate, Rings, Hourglass, Zigzag Lines, Big Pinwheel.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 28 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
