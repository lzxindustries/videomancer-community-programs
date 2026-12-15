# Blaze

Riley's Blaze: a black-and-white sunburst whose zigzag rings stream from the centre. Twist it; video bends the rays.

**P12 (Twist):** the depth of the zigzag. At the centre the rays are perfectly straight, a plain starburst; moving either way bends them into ever deeper zigzags (mirror images of each other), until the ends give Blaze at full violence.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | X | -100–100% | Moves the centre of the sunburst left or right; at the ends it is far off screen and the rays become near-parallel chevron stripes. |
| K2 | Y | -100–100% | Moves the centre of the sunburst up or down, with the same range. |
| K3 | Period | 0–100% | How tightly the zigzag rings are packed, from a few wide rings to many fine ones. |
| K4 | Rays | 4 / 5 / 6 / 7 / 8 / 10 / 12 / 14 / 16 / 20 / 24 / 28 / 32 / 40 / 48 / 64 | Number of rays, in 16 steps from 4 to 64. |
| K5 | Speed | -100–100% | Rings stream out of the centre (right of centre) or into it (left), faster toward either end. Centre holds them still. |
| K6 | Camera | 0–100% | How far the brightness of the picture bends the rays, so the subject appears as bent linework. 0% shows the clean figure. |
| S7 | Glide | Off / On | On eases the knobs and slider smoothly to their new settings; Off makes them act instantly. |
| S8 | Form | Zigzag / Checker | Zigzag: rays that change direction at every ring. Checker: a radial checkerboard tunnel that Twist shears into a spiral. |
| S9 | Shade | Flat / Shade | Flat: solid black-and-white bands. Shade: each ray band shaded as a ramp, like folded paper pleats. |
| S10 | Weight | Bold / Fine | With Flat: Bold gives equal bands, Fine gives thin white lines on black. With Shade: Bold gives four flat steps, Fine a smooth ramp. |
| S11 | Source | Video / Osc | Video: the input picture bends the rays. Osc: a built-in drifting wave pattern does instead. |
| P12 | Twist | -100–100% | Centre gives straight rays; moving either way deepens the zigzag, mirrored, up to full Blaze at the ends. |

## Presets

Blaze, Siemens Star, Warp Out, Spiral Checker, Paper Pleats, Pinstripe.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 40 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
