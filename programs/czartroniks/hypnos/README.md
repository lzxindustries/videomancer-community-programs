# Hypnos

Razor-sharp op-art rings: circle/square/hex/flower, off-screen centre, Vertigo spiral, warp, palettes, bipolar speed

**P12 (Speed):** sets the rings moving. At the centre they stand still; push up and they stream outward, pull down and they flow inward, faster towards each end, up to warp speed at the top.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Center X | -100–100% | Moves the rings' centre left and right, up to two screens off the frame. |
| K2 | Center Y | -100–100% | Moves the rings' centre up and down, up to two screens off the frame. |
| K3 | Period | 0–100% | Ring spacing, from wide bands to fine rings a few pixels apart. |
| K4 | Warp | -100–100% | Bends the ring spacing: one way the rings bunch toward the centre like a tunnel, the other way toward the edges like a dome. Even spacing at the centre. |
| K5 | Spiral | -8–8x | Turns the rings into a Vertigo spiral with up to eight arms, winding either way. Plain rings at the centre. |
| K6 | Duty | 5–95% | Thickness of the ink bands against the gaps between them. |
| S7 | Glide | Off / On | On eases the centre, spacing and warp smoothly to new settings and lets speed changes ease in. Off follows the knobs directly. |
| S8 | Form | Round / Angular | Round or Angular rings. With the Six-fold switch this gives circles, squares, flowers or hexagons. |
| S9 | Six-fold | Off / On | On makes the shapes six-fold: flowers with Round, hexagons with Angular. |
| S10 | Ink | White / Colour | White or coloured ink bands. Coloured ink on black paper gives rainbow rings whose hue travels with them. |
| S11 | Paper | Black / Colour | Black or coloured paper behind the rings: white ink on coloured paper gives white on blue, coloured ink on coloured paper gives red on turquoise. |
| P12 | Speed | -100–100% | Ring travel: still at the centre, streaming outward or inward towards the ends. |

## Presets

Op-Art Target, Vertigo, Riley Stripes, Rainbow Tunnel, Square Spiral, Hex Hive, Flower Bloom, Warp Speed.

## Technical notes

- Program type: synthesis; core `yuv444_30b`.
- Input-to-output latency: 0 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
