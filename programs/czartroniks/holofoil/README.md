# Holofoil

Rainbow holographic foil: grooved facets split a moving lamp's light into spectra; the camera is stamped in.

**P12 (Tilt):** tilts the foil into the light. At 0% it is mostly silver, with colour only near the lamp; around the middle about half the facets light up; at 100% every facet is ablaze with stacked rainbows.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Lamp X | 0–100% | Moves the lamp left or right across the foil; the rainbow bands and glints follow it. |
| K2 | Lamp Y | 0–100% | Moves the lamp up or down across the foil. |
| K3 | Pitch | 0–100% | Groove spacing: wide, calm rainbow bands at the low end, tight stacked rainbows at the high end. |
| K4 | Pattern | Pinwheel / Sunburst / Diamonds / Fish Scales / CD / Dot Matrix / Stars / Brushed | Facet pattern of the foil: Pinwheel, Sunburst, Diamonds, Fish Scales, CD, Dot Matrix, Stars or Brushed. |
| K5 | Orbit | -100–100 | The lamp circles its position one way (right of centre) or the other (left), faster toward either end, sweeping the bands across the facets. Centre holds it still. |
| K6 | Camera | 0–100% | How strongly the picture is stamped into the foil as smooth plates that flash and change colour as the lamp moves. 0% shows plain foil. |
| S7 | Lamp | Near / Far | Near: the lamp is close, so the bands curve across each facet. Far: distant light, each facet one flat colour. |
| S8 | Foil | Silver / Gold | Silver: silver foil with a pure spectrum. Gold: warmer gold foil and colours. |
| S9 | Orders | First / All | First: one calm, wide rainbow per facet. All: several rainbows stacked. |
| S10 | Surface | Flat / Embossed | Flat: plain facets. Embossed: dark outlines with a light lip on the lamp side, like a pressed hologram. |
| S11 | Source | Video / Osc | Video: the input picture is stamped into the foil. Osc: a slowly drifting built-in pattern is stamped in instead. |
| P12 | Tilt | 0–100% | Tilts the foil into the light, from mostly silver with colour near the lamp at 0% to every facet ablaze at 100%. |

## Presets

Init, Gold Sunburst, Ablaze, Far Diamonds, CD Rainbow, Starfield.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 48 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
