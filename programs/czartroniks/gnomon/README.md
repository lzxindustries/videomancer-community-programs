# Gnomon

Square posts at low sun cast long parallel shadows that swing round like clock hands. The slider lengthens them.

**P12 (Sun):** the length of the shadows. At 0 they are short stubs, as at high noon; around the middle they reach the next post; at 100% the field is mostly shadow, and as the sun turns, bars of light open and close between the posts.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | X | -100–100% | Pans the field of posts left and right. |
| K2 | Y | -100–100% | Pans the field of posts up and down. |
| K3 | Scale | 0–100% | Size of the grid, from many small posts to a few large ones. |
| K4 | Post | 0–100% | Thickness of the posts, from thin pins to blocks that almost touch. |
| K5 | Drift | -100–100% | Speed and direction at which the sun circles, swinging the shadows round like clock hands. Still at the centre; faster towards either end, one end clockwise, the other anticlockwise. |
| K6 | Camera | 0–100% | How strongly the picture shows through. Each post's square of ground lightens in steps where the picture is bright; at 0 the camera has no effect. |
| S7 | Glide | Off / On | On eases the knobs smoothly to new settings. Off follows them directly. |
| S8 | Form | Grid / Stagger | Grid lines the posts up in rows and columns. Stagger shifts every other row half a step over, like brickwork, which changes how the shadows weave. |
| S9 | Tone | Grey / Ink | Grey shows black shadows and white post tops on a light-grey ground. Ink is black shadows on white, with the posts shown only as notches cut out of the shadows. |
| S10 | Weight | Bold / Fine | Bold fills the shadows. Fine draws only the outlines of the shadows and posts, like an architect's plan. |
| S11 | Source | Video / Osc | Video lets the input picture set the tones; Osc uses a built-in moving pattern of light and dark diamonds instead. |
| P12 | Sun | 0–100% | Shadow length, from short stubs to long shadows covering most of the field. |

## Presets

Gnomon, Noon, Long Shadows, Brickwork, Plan, Relief.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 28 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
