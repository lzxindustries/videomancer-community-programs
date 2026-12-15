# Survey

The camera read as height and drawn as a shaded survey map: layer tints, contours, a sun; the slider raises the sea.

**P12 (Sea Lvl):** raises the sea. At 0% the whole map is dry land with every contour showing; as the slider rises, the low ground floods, until at 100% only a few island peaks are left.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Sun | 0–360deg | Turns the direction of the sunlight that shades the hills, all the way round. The light also swings gently by itself. |
| K2 | Relief | 0–100% | Depth of the hill shading, from a flat map at 0% to deep relief. With Hachures, it sets how heavy the strokes are. |
| K3 | Interval | 8–40 | Contour spacing, from about 8 to 40 height bands across the map. |
| K4 | Map | Atlas / Swiss / Nautical / Thermal | Map style: Atlas (green lowlands to brown hills and snow), Swiss (pale, soft tints), Nautical (a sand-coloured chart with a pale sea) or Thermal (purple to orange to yellow-white on a dark ground). |
| K5 | Tide | -100–100 | Speed of the tide that rises and falls along the coast, with surf lines running in to the beach. Centre is slack water. |
| K6 | Camera | 0–100% | How much of the height comes from the picture. 0% draws a built-in drifting terrain alone. |
| S7 | Land | Light high / Dark high | Light high: bright parts of the picture become hills. Dark high: dark parts do. |
| S8 | Lines | Contours / Hachures | Contours: even height lines, every fifth one bold. Hachures: short strokes that point down the slopes. |
| S9 | Sea | Tints / Waterlines | Tints: the sea in shades of blue by depth. Waterlines: a white sea with lines echoing the coast. |
| S10 | Grid | On / Off | On draws a grid of parallels and meridians and a map border with a black-and-white scale; Off hides them. |
| S11 | Source | Video / Osc | Video: the input picture is the terrain. Osc: a built-in landscape is used instead. |
| P12 | Sea Lvl | 0–100% | Raises the sea, from dry land at 0% to a few island peaks at 100%. |

## Presets

Init, Island, Dry Land, Archipelago, Swiss Relief, Engraved Chart, Thermal Osc.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 44 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
