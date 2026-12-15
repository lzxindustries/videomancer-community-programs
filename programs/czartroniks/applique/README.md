# Applique

Re-renders video as flat regions cut from patterned cloth: quilt blocks, weaves, stripes, checks, dots and tiles.

**P12 (Levels):** how many brightness levels the picture is cut into. At 2 it is two big pieces of cloth; at 8 the cloth follows most of the picture's detail.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Pattern | Quilt / Weave / Stripe / Check / Dots / Tile / Deco / Hatch | Chooses the set of eight fabrics, one per brightness level: quilt blocks, woven cloth, shirt stripes, checks and tartans, dots, tiles, Art Deco patterns, or sepia hatching. |
| K2 | Hue | 0–360deg | Turns every colour round the colour wheel in 16 steps. |
| K3 | Depth | 0–100% | Contrast between the two tones of each pattern and of the embossed edges. At 0 the cloth is nearly flat. |
| K4 | Colour | Source / Tint / Palette / Patchwork | Where the colours come from. Source uses each region's own colour, Tint turns the region's hue, Palette uses the set's own two colours per level, Patchwork gives regions of different colour different cloth. |
| K5 | Scale | 0–100% | Zooms every pattern smoothly, from small cells up to about 16 times larger. |
| K6 | Drift | 0–100% | Slides the cloth, mostly sideways. Still at 0, faster as you turn it up. |
| S7 | Seams | Off / On | On draws a thin black seam wherever one piece of cloth meets another. |
| S8 | Thresholds | Fixed / Adaptive | Fixed cuts the levels at equal brightness steps. Adaptive balances them so each level covers about the same area of the picture. |
| S9 | Invert | Normal / Invert | Invert swaps the two tones of every pattern. |
| S10 | Relief | Flat / Embossed | Embossed gives every pattern edge a lit side and a shaded side, as if lit from the upper left. Flat looks printed. |
| S11 | Tone Filter | Off / On | On smooths the camera's brightness and colour before cutting, giving fewer, larger pieces that hold still on live video. Off gives finer, busier pieces that flicker more. |
| P12 | Levels | 2–8 | Number of brightness levels: from 2 big regions up to 8 detailed ones. |

## Presets

Quilt, Weave Source, Awning, Tartan, Pop Dots, Tile, Deco Drift, Engraving.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 84 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
