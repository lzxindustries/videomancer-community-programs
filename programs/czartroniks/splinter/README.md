# Splinter

Pinwheel tiling: right triangles split into five turned copies, shattering on an endless spiral zoom.

**P12 (Shatter):** how far the triangles have broken. At 0% a few great triangles fill the screen; as the slider rises, pieces split one by one, big and small side by side, until at 100% splinters cover the screen.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | X | -100–100% | Moves the centre of the spiral zoom left or right; the tiling slides with it. |
| K2 | Y | -100–100% | Moves the centre of the spiral zoom up or down; the tiling slides with it. |
| K3 | Scale | 0–100% | Size of the largest triangles on screen. |
| K4 | Gap | 0–100% | Width of the black cracks between triangles, from a hairline at 0% to pointed shards on black at 100%. |
| K5 | Drift | -100–100% | Speed of the endless spiral zoom: right of centre zooms in, left zooms out, centre holds it still. |
| K6 | Camera | 0–100% | How strongly the picture shows as white splinters inside the smallest triangles; bright areas break into a dense mosaic. 0% shows the clean tiling. |
| S7 | Glide | Off / On | On eases the knobs and slider smoothly to their new settings; Off makes them act instantly. |
| S8 | Lines | Finest / All | Finest: every crack the same width. All: cracks around bigger triangles are wider, so the triangles-within-triangles show. |
| S9 | Tone | Grey / Ink | Grey: four flat greys. Ink: black and white by which way each triangle is mirrored; the picture's splinters invert what is under them. |
| S10 | Weight | Bold / Fine | Bold: filled triangles. Fine: outlines only. |
| S11 | Source | Video / Osc | Video: the splinters follow the input picture. Osc: they follow a built-in drifting triangle pattern instead. |
| P12 | Shatter | 0–100% | How far the triangles have broken, from a few great triangles at 0% to splinters everywhere at 100%. |

## Presets

Federation Sq, Great Triangles, Splinters, Shards, Ink Pinwheel, Wireframe.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 40 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
