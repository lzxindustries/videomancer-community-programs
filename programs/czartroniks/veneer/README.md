# Veneer

Re-renders video as flat regions filled with generative organic textures (stone, timber, tide, hide) or ink colour.

**P12 (Levels):** the number of brightness levels the picture is split into: at 2 it becomes two big flat shapes, at 8 most of the picture's structure comes through as textured regions.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Texture | Stone / Timber / Tide / Moss / Hide / Ember / Orchid / Paper | Picks the texture set used to fill the regions: Stone (veins, marble, agate), Timber (wood grain, burl rings), Tide (ripples, clouds), Moss (spots, camouflage, crackle), Hide (spots, tiger and zebra stripes), Ember (lava), Orchid (magenta and teal agate) or Paper (sepia mottle). In Ink fill it sets the wash character and palette. |
| K2 | Hue | 0–360deg | Turns every colour around the colour wheel in 16 steps. |
| K3 | Depth | 0–100% | Texture fill: how strong the texture's contrast and relief are. Ink fill: how much wash shows in the flat regions; 0% gives plain flat mattes. |
| K4 | Colour | Source / Tint / Palette / Patchwork | Where the region colours come from: Source uses each region's own colour, Tint turns its hue, Palette uses the texture set's two colours for each brightness level, and Patchwork mixes level, hue and saturation so neighbouring regions get different textures. |
| K5 | Drift | 0–100% | Sets the textures flowing; 0% holds them still and higher settings move them faster. |
| K6 | Relief | Flat / Soft / Embossed / Deep | Shading from the texture's slope: Flat, Soft, Embossed or Deep. |
| S7 | Fill | Ink / Texture | Ink fills each region with its flat colour on a black ground for the darkest level; Texture fills them with the chosen texture set. |
| S8 | Thresholds | Fixed / Adaptive | Fixed splits brightness into equal steps; Adaptive sets the steps from the picture so each level covers about the same area. |
| S9 | Invert | Normal / Invert | Invert flips the texture so dark lines become light and the relief turns over. |
| S10 | Light | Left / Right | Chooses whether the relief is lit from the left or the right. |
| S11 | Detail | Normal / Dense | Dense doubles the texture detail, giving twice as many bands and veins. |
| P12 | Levels | 2–8 | The number of brightness levels the picture is split into, from 2 big shapes up to 8 for most of the picture's structure. |

## Presets

Timber, Stone Source, Tide Drift, Moss Patch, Hide, Ember Deep, Orchid Tint, Paper Wash.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 84 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
