# Whorl

Nested polygons that turn into circles, then flowers, as they go out; the nest whirls and streams. Video bends the bands.

**P12 (Evolve):** how much the shapes change as they go out. At 0% every band is the same sharp polygon with no twist; at 50% a pinched polygon at the centre rounds into a circle and opens into a flower toward the edges, with a gentle twist; at 100% the change happens within the inner half of the screen and the twist doubles into a whirlpool.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | X | -100–100% | Moves the centre of the nest left or right, out to two screens off frame; a detent at the middle centres it. |
| K2 | Y | -100–100% | Moves the centre of the nest up or down, out to two screens off frame; a detent at the middle centres it. |
| K3 | Scale | 0–100% | How tightly the bands are packed, from a few wide bands to many fine ones. |
| K4 | Sides | 3 / 4 / 5 / 6 / 8 | Number of sides of the polygons: 3, 4, 5, 6 or 8. |
| K5 | Drift | -100–100% | Bands stream out of the centre (right of centre) or into it (left), faster toward either end. Centre holds them still. |
| K6 | Camera | 0–100% | How strongly the brightness of the picture bends the bands, so the subject appears as warped rings. 0% shows the clean figure. |
| S7 | Glide | Off / On | On eases the knobs and slider smoothly to their new settings; Off makes them act instantly. |
| S8 | Arms | Rings / Spiral | Rings: closed nested bands. Spiral: the bands wind into spiral arms. |
| S9 | Tone | Grey / Ink | Grey: four grey steps. Ink: black and white bands. |
| S10 | Weight | Bold / Fine | Bold: full bands. Fine: thin lines. |
| S11 | Source | Video / Osc | Video: the input picture bends the bands. Osc: a built-in diamond pattern does instead. |
| P12 | Evolve | 0–100% | From a plain nest of sharp polygons at 0% through polygon-to-circle-to-flower at 50% to a steep, twisting whirlpool at 100%. |

## Presets

Whorl, Nested Squares, Rose Window, Whirlpool, Fine Pentagons, Spiral Vortex.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 44 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
