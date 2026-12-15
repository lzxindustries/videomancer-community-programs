# Slinky

A shape trailed by graded copies along a swinging path: an echo tube that coils like a Slinky.

**P12 (Extrude):** how many copies trail the head, from a single shape at the bottom to a train of 13 at the top; each new copy fades in smoothly at the tail, so sliding up extrudes the shape into a coiling tube.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Scale | 0–100% | Size of the head shape; the trailing copies follow it. |
| K2 | Colour | 1–16 | Picks one of 16 colour palettes for the background, the outlines and the colour grade that runs from the head to the tail. |
| K3 | Depth | 0–100% | How far the path swings across the screen. At 0% every copy sits on the centre; at 100% the tube sweeps nearly the full width. |
| K4 | Rate | -100–100 | Speed and direction of the swing. The centre holds it still; either side runs it from a slow minute-long cycle up to two cycles a second. |
| K5 | Spread | 0–100% | How far apart the copies trail along the path, from a tight continuous tube to separate echoes. |
| K6 | Camera | 0–100% | How strongly the input picture shows inside each copy, tinted by its grade colour. At 0% the copies are plain graded shapes; higher settings add more contrast from the picture. |
| S7 | Wave | Smooth / Snap | Smooth swings the tube continuously; Snap makes the head hop between eight stations, the copies following one after another. |
| S8 | Field | Swing / Orbit | Swing moves the tube along a figure-eight; Orbit moves it around an ellipse. |
| S9 | Form | Ring / Square | Ring draws round copies; Square draws squares with rounded corners. |
| S10 | Body | Solid / Wire | Solid draws filled, outlined copies stacked on top of each other; Wire draws only their outlines, see-through. |
| S11 | Source | Video / Osc | Video lights the copies from the live input; Osc uses a built-in drifting diamond pattern instead. |
| P12 | Extrude | 0–100% | How many copies trail the head, from a single shape up to 13; each new copy fades in at the tail. |

## Presets

Slinky, Coil, Wire Tunnel, Hop Squares, Echo Windows, Horn.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 16 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
