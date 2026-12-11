# Kirlian

The camera on a Kirlian plate: violet streamers fork and crackle off the subject's outline; arcs jump the gaps at full voltage.

**P12 (Voltage):** the plate voltage: low settings give a glow hugging the subject's outline, rising settings send out longer and longer streamers, and toward the top arcs of lightning jump across the gaps in the background.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Reach | 0–100% | Length of the streamers reaching out from the outline. |
| K2 | Branching | 0–100% | Turns straight spikes into crooked, wandering streamers that fork into bushes. |
| K3 | Grain | 0–100% | Spacing of the streamers, from sparse thick ones to dense fine hair. |
| K4 | Colour | Kirlian / Plasma / Ice / Rack | Colour scheme: Kirlian (violet and white), Plasma (magenta and orange), Ice (cyan and white) or Rack (a rainbow by distance from the outline). |
| K5 | Crackle | -100–100 | How fast the streamers re-form and crackle. The centre holds them still; away from the centre they flicker faster and crawl around the outline, left and right setting the direction. |
| K6 | Camera | 0–100% | Crossfades what the plate sees, from the built-in pattern at 0% to the camera at 100%. |
| S7 | Polarity | Positive / Negative | Positive sends streamers out from the outline; Negative beads round tufts along it instead. |
| S8 | Discharge | Corona / Lightning | Corona draws a fine fur of streamers; Lightning draws fewer, longer, bushy forked bolts. |
| S9 | Object | Silhouette / Glass | Silhouette shows the subject as a black shape; Glass lights up the tone contours inside it as glowing lines. |
| S10 | Halo | On / Off | On surrounds the subject with a soft glow; Off leaves the streamers on black. |
| S11 | Source | Video / Osc | Video puts the live input on the plate; Osc uses a built-in pattern of drifting polygon rings instead. |
| P12 | Voltage | 0–100% | The plate voltage, from a glow hugging the outline to long streamers, with arcs jumping across the background near the top. |

## Presets

Init, Breakdown, Glass Plate, Lichtenberg, Tufts, Rack Rainbow.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 36 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
