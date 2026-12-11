# Dipole

A bipolar checkerboard: the lines of force between two charges in black and white; they stream, video bends them.

**P12 (Gap):** the distance between the two poles. At 0% they almost touch and the pattern is a tight flower of circles; around 50% it shows two eyes; at 100% the poles are far off screen and the field crossing the screen is almost even.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | X | -100–100% | Moves the pair of poles left or right, out to a quarter screen past either edge. |
| K2 | Y | -100–100% | Moves the pair of poles up or down. |
| K3 | Period | 4 / 5 / 6 / 8 / 10 / 12 / 16 / 20 / 24 / 32 | Number of bands around each pole, from 4 broad bands to 32 fine ones. |
| K4 | Turn | -180–180deg | Turns the line between the two poles through a full circle. |
| K5 | Drift | -100–100% | Bands stream out of one pole into the other while the cross bands creep round; right and left of centre run it in opposite directions, centre holds it still. |
| K6 | Camera | 0–100% | How far the brightness of the picture pushes the lines aside, so the subject bends the whole net. 0% shows the clean figure. |
| S7 | Glide | Off / On | On eases the knobs and slider smoothly to their new settings; Off makes them act instantly. |
| S8 | Weave | Lines / Checker | Lines: the lines of force alone. Checker: lines and circles woven into a black-and-white checkerboard. |
| S9 | Charge | Opposite / Like | Opposite: a source and a sink, the lines flowing from one pole to the other. Like: two sources pushing apart across a saddle, ringed by oval bands. |
| S10 | Weight | Bold / Fine | Bold: equal black and white bands. Fine: thin lines (a net of both families in Checker). |
| S11 | Source | Video / Osc | Video: the input picture bends the net. Osc: a built-in drifting diamond pattern does instead. |
| P12 | Gap | 0–100% | Distance between the poles, from a tight flower at 0% through two eyes at 50% to an almost even field at 100%. |

## Presets

Two Eyes, Faraday, Saddle Net, Flower, Uniform Field, Cassini Osc.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 40 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
