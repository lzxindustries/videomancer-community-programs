# Dichroic

Slats of dichroic glass turning in a wave on a light table: the colour is the angle, overlaps multiply, Twist makes helices.

**P12 (Twist):** twists each slat along its length: at 0% the slats are rigid bands coloured only by their tilt, and toward 100% every slat becomes a rainbow helix, the neighbours' turns lining up into a lattice of lenses.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Angle | 0–100% | How far the wave turns the slats, from a gentle rock between two colours to slats rolling right over through every colour. |
| K2 | Waves | 0–100% | How many waves run across the slats at once, from one slow sweep to slats rippling against their neighbours. |
| K3 | Slats | 0–100% | Number of slats, from 8 broad ones to 42 narrow ones. |
| K4 | Coating | Magenta/Green / Cyan/Red / Gold/Blue / Rainbow | The glass coating, which sets the colours each slat passes through as it turns: Magenta/Green, Cyan/Red, Gold/Blue or Rainbow. |
| K5 | Wave | -100–100% | Speed and direction of the turning wave. The centre holds it still; either end runs it fast, about a cycle every two seconds. |
| K6 | Camera | 0–100% | How far the input picture turns the slats, so the subject shows as colour bends across the glass. At 0% you see the wave alone. |
| S7 | Glide | Off / On | On: Angle, Slats and Twist ease smoothly into place. Off: they follow the knobs immediately. |
| S8 | Shape | Rows / Columns | Rows lays the slats horizontally; Columns turns them 90 degrees to run vertically. |
| S9 | Light | Transmit / Reflect | Transmit shows the glass as coloured filters on a white light table; Reflect shows the complementary colours glowing on black. |
| S10 | Edge | Clean / Leaded | Leaded adds dark lead lines along the slat edges; Clean leaves them bare. |
| S11 | Source | Video / Osc | Video turns the slats from the live input; Osc uses a slow built-in diagonal wave instead. |
| P12 | Twist | 0–100% | Twists each slat along its length, from rigid bands to rainbow helices that line up into a lattice of lenses. |

## Presets

Init, Rigid Glass, Helix, Columns, Rainbow Reflect, Leaded Gold.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 40 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
