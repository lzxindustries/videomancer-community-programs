# Phasor

Motion without movement: the picture's detail turns in phase, so it flows endlessly and goes nowhere.

**P12 (Depth):** how much detail turns: the fine band alone, then the middle and coarse bands, then the drive rises for a bold relief.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Twist | 0–100% | Twists the phase across the screen, from none to four turns left to right. |
| K2 | Field | Pan / Part / Zoom / Swirl / Shear / Luma | Which way the picture flows: Pan, Part, Zoom, Swirl, Shear, or Luma (bright one way, dark the other). |
| K3 | Angle | 0–100% | Mix of sideways and up-down flow, from sideways only to both (in Pan, up-down only at the top). |
| K4 | Spectrum | 0–100% | Colour fringes thrown off the turning detail. |
| K5 | Flow | -100–100% | Speed and direction of the turn; the centre holds it still. |
| K6 | Video | 0–100% | How much of the camera picture stays under the turning detail. |
| S7 | Motion | Smooth / Step | Smooth turns the phase continuously; Step moves it in quarter turns. |
| S8 | Bands | Linked / Counter | Linked turns every band together; Counter sends the coarse band the other way. |
| S9 | Lines | Relief / Neon | Relief shows the turning detail as raised relief; Neon folds it into bright lines on a slightly darker picture. |
| S10 | Way | Out / Cross | Out keeps the field as drawn; Cross flips the sideways direction and keeps the up-down one. |
| S11 | Source | Video / Osc | Video turns the live input; Osc uses a built-in pattern of coloured diagonal planes instead. |
| P12 | Depth | 0–100% | How much detail turns: the fine band alone, then the middle and coarse bands, then the drive rises for a bold relief. |

## Presets

Init, Hairline, Streaming, Zoom, Swirl, Neon Twist, Luma Split, Step March.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 112 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
