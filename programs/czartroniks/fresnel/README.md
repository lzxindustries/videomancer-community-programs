# Fresnel

Zone plates in black and white: rings stream from the centre, two plates beat into marching moire. Video bends them.

**P12 (Speed):** sets the rings streaming. At the centre the pattern is still; pushing up makes the rings flow outward and pulling down makes them flow inward, from about a minute per ring just off centre to a fast pour at the ends. With Pair on, the moiré stripes march sideways as the rings move.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | X | -100–100% | Moves the plate centre left or right (with Pair, the second plate moves the opposite way), out to about two screens off frame. |
| K2 | Y | -100–100% | Moves the plate centre up or down (with Pair, the second plate moves the opposite way). |
| K3 | Period | 0–100% | Size of the rings, from fine, tight rings to a few big ones. |
| K4 | Form | 0–100% | Shape of the plate: round at 0%, then elliptical, then parallel chirp bars around 44%, and a saddle of hyperbolas at 100%. |
| K5 | Turn | 0–180 | Rotates the plate's shape through a half turn (0 and 180 look the same). |
| K6 | Camera | 0–100% | How strongly the brightness of the picture pushes the rings, so the subject bends the pattern. 0% shows the clean plate. |
| S7 | Glide | Off / On | On eases the knobs and slider smoothly to their new settings; Off makes them act instantly. |
| S8 | Pair | Single / Pair | Single: one zone plate. Pair: two plates on opposite sides of the centre, overlaid into marching moiré stripes. |
| S9 | Ghosts | Clean / Raw | Clean: smooth, crisp rings. Raw: hard-edged rings that alias into a grid of ghost plates. |
| S10 | Weight | Bold / Fine | Bold: equal black and white rings. Fine: thin white rings on black. |
| S11 | Source | Video / Osc | Video: the input picture bends the rings. Osc: a built-in drifting diamond pattern does instead. |
| P12 | Speed | -100–100% | Rings stream outward (up) or inward (down), faster toward either end. Centre holds them still. |

## Presets

Moire, Zone Plate, Warp, Still, Saddle, Chirp Bars, Ghost Plates, Pencil Web.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 32 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
