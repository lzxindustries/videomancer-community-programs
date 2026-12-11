# Scallop

Seigaiha wave scales in black and white: arc fans that open on the slider; video bends the arcs.

**P12 (Fan):** opens every scale's fan: at 0% the scales are small ringed buds on a black ground; they grow until they touch at about two thirds (the classic wave pattern) and overlap deeper until at 100% only bold wave crests are left.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | X | -100–100% | Pans the pattern of scales left and right. |
| K2 | Y | -100–100% | Pans the pattern of scales up and down. |
| K3 | Period | 0–100% | Size of the scales, zooming from a fine pattern of many small scales to a few large ones. |
| K4 | Rings | 1 / 2 / 3 / 4 / 5 / 6 / 7 / 8 | How many arcs are drawn inside each scale, from 1 to 8. At very small sizes fewer arcs are drawn so the lines stay crisp. |
| K5 | Overlap | 0–100% | How far apart the rows are: low settings tuck the rows deep into flattened fans, the centre gives the classic wave pattern, and high settings pack the scales as whole discs, like coins. |
| K6 | Camera | 0–100% | How far the input picture bends the arcs inside each scale while the scale outlines stay put. At 0% you see the clean pattern; at 100% the subject reads as bold, distorted linework. |
| S7 | Glide | Off / On | On: knob moves ease smoothly into place. Off: the pattern follows the knobs immediately. |
| S8 | Form | Round / Pointed | Round draws circular scales; Pointed draws diamond scales and chevrons. |
| S9 | Shade | Flat / Shade | Flat draws two-tone black and white arcs; Shade ramps each arc from dark to white like a shell, with a thin black line between scales. |
| S10 | Weight | Bold / Fine | With Flat: Bold draws equal black and white bands, Fine draws thin white arcs on black. With Shade: Bold shades in four flat steps, Fine in a smooth ramp. |
| S11 | Source | Video / Osc | Video bends the arcs from the live input; Osc uses a built-in drifting diamond pattern instead. |
| P12 | Fan | 0–100% | Opens the fan: small ringed buds on black at 0%, the classic wave scales at about two thirds, and only bold overlapping wave crests at 100%. |

## Presets

Seigaiha, Shell, Deco Fan, Chevron, Buds, Dragon Scale.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 32 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
