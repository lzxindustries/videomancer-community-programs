# Koch

Koch snowflake in nested pointed bands, or an endless dive into its tip. Depth grows the spikes; camera = a flake screen.

**P12 (Depth):** grows the snowflake one generation at a time: at 0% it is a plain triangle, at 50% the six-pointed star is sprouting its second set of spikes, and at 100% the full curve is drawn as finely as the screen can show. In Dive, 0% leaves a single corner and sliding up fills it with spikes.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | X | -100–100% | Flake: moves the snowflake left and right. Dive: moves the tip being zoomed into. |
| K2 | Y | -100–100% | Flake: moves the snowflake up and down. Dive: moves the tip up and down. |
| K3 | Scale | 0–100% | Flake: size of the snowflake, from small to far larger than the screen; past the default the view slides in toward one notch of its edge. Dive: shifts how far into the zoom you are. |
| K4 | Bands | 0–100% | Width of the nested bands, from fine stripes to broad ones. |
| K5 | Drift | -100–100% | Streams the bands outward from the curve or inward toward it; in Dive it also zooms into or out of the tip. The centre holds it still, and the speed rises toward either end. |
| K6 | Camera | 0–100% | Overlays a screen of little star-shaped flakes, one per small block, sized by the input picture's brightness, so the subject reads as a halftone behind the snowflake. At 0% you see the clean figure. |
| S7 | Glide | Off / On | On: knob moves ease smoothly into place. Off: the picture follows the knobs immediately. |
| S8 | View | Flake / Dive | Flake draws the whole snowflake; Dive zooms endlessly into one of its points. |
| S9 | Tone | Grey / Ink | Grey shades the bands in four flat greys with a white rim; Ink makes it pure black and white. |
| S10 | Weight | Bold / Fine | Bold draws equal solid bands; Fine draws a line on every band edge, with the rim as the boldest line. |
| S11 | Source | Video / Osc | Video sizes the star screen from the live input; Osc uses a built-in drifting diamond pattern instead. |
| P12 | Depth | 0–100% | Grows the snowflake's generations, from a plain triangle at 0% through a six-pointed star to the full fine-edged curve at 100%. |

## Presets

Snowflake, Dive, Plate, Ink Star, Coastline, Ink Dive.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 48 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
