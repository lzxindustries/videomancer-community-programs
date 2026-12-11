# Carousel

Rings of translucent discs growing outward, alternate rings turning against each other; Twist shears them into a vortex.

**P12 (Twist):** shears the rings into spirals. At 0% the discs are round and sit in concentric rings; at 50% they lean into ovals winding as spiral arms; at 100% they form a tight vortex (with Turn on Counter, the two lean directions cross into a woven herringbone; on Locked, a single spiral galaxy).

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | X | -100–100% | Moves the centre of the rings left or right, out to a screen off frame at the ends. |
| K2 | Y | -100–100% | Moves the centre of the rings up or down, out to a screen off frame at the ends. |
| K3 | Scale | 0–100% | Spacing of the rings, from dense radial chains of discs at 0% to separate rings at 100%. |
| K4 | Beads | 6 / 8 / 12 / 18 / 24 / 32 | Number of discs in each ring: 6, 8, 12, 18, 24 or 32. |
| K5 | Drift | -100–100% | The rings zoom outward (right of centre) or inward (left) while alternate rings turn against each other, faster toward either end. Centre holds them still. |
| K6 | Camera | 0–100% | How strongly the picture sizes the discs: bright areas swell them toward touching, dark areas shrink them to points, so the subject shows as a silhouette. 0% shows the clean figure. |
| S7 | Glide | Off / On | On eases the knobs and slider smoothly to their new settings; Off makes them act instantly. |
| S8 | Turn | Counter / Locked | Counter: alternate rings turn and lean against each other, in dark and light rings. Locked: all rings turn together, making dark and light spokes. |
| S9 | Tone | Grey / Ink | Grey: overlapping discs build up in four grey steps. Ink: pure black and white. |
| S10 | Weight | Bold / Fine | Bold: large overlapping discs. Fine: small beads, like strings of pearls on black. |
| S11 | Source | Video / Osc | Video: the input picture sizes the discs. Osc: a built-in drifting diamond pattern does instead. |
| P12 | Twist | 0–100% | Leans the discs, from round discs in rings at 0% through spiral arms at 50% to a tight vortex at 100%. |

## Presets

Carousel, Vortex, Spokes, Pearls, Ink Lace, Big Six.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 40 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
