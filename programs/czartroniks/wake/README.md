# WAKE

Motion key: effects land only where the picture moves, not where it is bright. Wake trails, presence mode, held keys.

**P12 (Stir):** motion sensitivity. At the very bottom nothing triggers the effect and you see the plain picture; as you raise it, smaller and slower movement lights up, until at 100% almost any motion is keyed.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Wake | 0–100% | How long the effect lingers after movement stops, from a brief flicker up to about a second of trail behind a moving subject. |
| K2 | Floor | 0–100% | Ignores small changes such as noise and grain. Turn it up so only clearer movement triggers the effect. |
| K3 | Chroma | 0–200% | How much colour changes count as movement: 0% reacts to brightness changes only, the middle weighs colour and brightness equally, 200% favours colour. |
| K4 | Softness | 0–100% | Shape of the keyed areas: blocky cells at the very bottom, then from a firm outline up to a wide, soft glow. |
| K5 | Detail | 0–100% | At 0% the effect fills soft blobs around moving areas; turning up makes it cling to the moving edges and texture. |
| K6 | Effect | Matte / Heat / Mono / Quarter Turn / Negative / Solarize / Crush / Smear / Cloak | What appears where the picture moves: Matte (the motion key, white on black), Heat (black through blue, magenta, red and yellow to white over a dimmed picture), Mono, Quarter Turn (hues rotated), Negative, Solarize, Crush (posterised), Smear (horizontal blocks) or Cloak (currently the same as Matte). |
| S7 | Mode | Motion / Presence | Motion keys what is moving right now. Presence keys whatever is new: something that walks in and stops stays keyed, fading back into the background over about a minute. |
| S8 | Plate | Live / Hold | Hold freezes the background the picture is compared against, so anything that differs from that moment stays keyed until you switch back to Live. |
| S9 | Steady | Off / On | On ignores camera pans, fades and scene cuts, so only real movement in the scene triggers the effect. |
| S10 | Hold Key | Off / On | On freezes the keyed areas where they are: the effect keeps playing inside them while the scene moves on underneath. |
| S11 | Key | Normal / Invert | Invert puts the effect everywhere except where the picture moves. Heat ignores it. |
| P12 | Stir | 0–100% | Motion sensitivity: nothing is keyed at the very bottom; raising it lets smaller and slower movement trigger the effect. |

## Presets

First Look, Color Pop, Long Wake, Nervous, Contour, Spotlight, Steady Smear.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 12 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
