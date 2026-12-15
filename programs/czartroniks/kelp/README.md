# Kelp

A wall of swaying colored ribbons that snake around a soft copy of the picture.

**P12 (Snake):** how far the ribbons snake: at 0% they hang straight and only the picture moves them, and sliding up adds a deeper lean to the sway and fans the ribbons apart into travelling S-curves.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Waves | 0–100% | How many ribbons run across the screen, from a few broad ones to a dense wall of over a hundred. |
| K2 | Length | 0–100% | Length of the sway, from long gentle curves to tight wiggles. |
| K3 | Hue | 0–100% | Turns the ribbons' colours around the colour wheel. |
| K4 | Speed | -100–100% | Speed and direction of the sway. The centre freezes it; either side sends the waves travelling up or down. |
| K5 | Width | 0–100% | How wide the ribbons are, from hairlines to fat bands. |
| K6 | Camera | 0–100% | How much the picture pushes, fattens and swings the ribbons so the subject shows through. At 0% you get a plain wall of swaying ribbons. |
| S7 | Flow | Bend / Part | Bend pushes the ribbons sideways by the picture's brightness; Part parts them around bright shapes on both sides. |
| S8 | Color | Palette / Image | Palette gives each ribbon its own hue; Image colours the ribbons with the picture's own colours and brightness. |
| S9 | Ribbon | Flat / Round | Flat draws solid ribbons; Round shades them with dark edges and a bright middle, like tubes. |
| S10 | Fat | Bright / Dark | Chooses which tones fatten and push the ribbons: the bright parts of the picture or the dark parts. |
| S11 | Source | Video / Osc | Video shapes the ribbons from the live input; Osc uses a built-in pattern instead. |
| P12 | Snake | 0–100% | How far the ribbons snake and fan. At 0% they hang straight and only the picture bends them; higher settings add deep swaying S-curves. |

## Presets

Kelp, Parting, Picture Ribbons, Engraving, Big Swell, Osc Garden.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 24 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
