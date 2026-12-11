# Louver

Two-sided slats turning in a travelling wave, lit like blinds; Twist winds them into ribbons.

**P12 (Twist):** twists each slat along its length. At 0 the slats are rigid; turned up they twist into ribbons, and at 100% they pinch into chains of beads.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Scale | 0–100% | Slat size, from many thin rows to a few wide ones. Zooms about the screen centre. |
| K2 | Blade | 20–100% | Width of each blade, from thin blades with wide gaps to closed shutters. |
| K3 | Depth | 0–100% | How far the wave turns the slats. At 0 they lie flat; near the top they spin right round. |
| K4 | Rate | -100–100 | Speed and direction of the wave rolling through the slats. Still at the centre; faster towards either end, from one cycle a minute up to two cycles a second. |
| K5 | Colour | 1–16 | Chooses one of 16 colour palettes for the gaps, the slats' front and back faces and their edges. |
| K6 | Camera | 0–100% | How strongly the picture turns each slat, so bright parts of the picture open the blinds like a halftone. At 0 only the wave moves the slats. |
| S7 | Wave | Smooth / Snap | Smooth turns the slats continuously. Snap makes them hold, then flip quickly. |
| S8 | Field | Linear / Radial | Linear rolls the wave through the rows. Radial sends it out in a ripple from the centre. |
| S9 | Axis | Across / Down | Across gives horizontal slats; Down gives vertical slats. |
| S10 | Face | Palette / Video | Palette colours the front faces from the palette. Video shows the input picture on the front faces, shaded by their turn. |
| S11 | Source | Video / Osc | Video lets the input picture turn the slats; Osc uses a built-in drifting pattern instead (with its own colours on the faces). |
| P12 | Twist | 0–100% | Twist along each slat, from rigid slats to ribbons to chains of beads. |

## Presets

Ribbons, Tri-Vision, Ripple Blinds, Helix Field, Bead Curtain, Picture Blinds.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 36 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
