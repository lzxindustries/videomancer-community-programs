# Speccy

ZX Spectrum re-render: 8 colours, two per 8x8 cell (attribute clash), dither textures, tape-loading border.

**P12 (Dither):** how much dither texture is used. At 0% the picture is flat poster shapes with only their edges dithered; raising the slider spreads the dither pattern across more of the tones, until at 100% it covers the full range.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Size | Fine / ZX / Big / Chunky / Huge | Size of the chunky pixels: Fine, ZX (the classic look, default), Big, Chunky or Huge. They stay the same size relative to the screen height at every resolution. |
| K2 | Pattern | Bayer / Streak / Hatch / Stipple | Dither texture: Bayer (ordered dots), Streak (horizontal dashes), Hatch (diagonal lines) or Stipple (random grain). |
| K3 | Level | 0–100% | Brightness threshold: turning up gives more coloured ink, turning down more black. |
| K4 | Colour | 0–100% | Colour strength before the picture is cut to eight colours, from tones only at 0% to strongly coloured at 100%. |
| K5 | Hue | RGB / GBR / BRG / RBG / BGR / GRB | Swaps the colour channels around (RGB, GBR, BRG, RBG, BGR, GRB) for six different colourings of the same picture. |
| K6 | Camera | 0–100% | Brightness of the incoming picture; 0% is black. |
| S7 | Clash | Off / On | On: only two colours per 8x8 cell, with the blocky colour clash of the real machine. Off: any of the eight colours on every pixel. |
| S8 | Bright | All / Auto | All: every colour at full brightness. Auto: cells drop to the dimmer colour set unless they are mostly bright. |
| S9 | Night | Off / On | On: blue shadows and yellow highlights with no white, the classic loading-screen palette. |
| S10 | Border | Off / Load | Load: frames the picture in a 4:3 window with flashing tape-loading stripes in the border. |
| S11 | Source | Video / Osc | Video: redraws the input picture. Osc: redraws a built-in drifting pattern instead. |
| P12 | Dither | 0–100% | From flat poster shapes with dithered edges at 0% to dither across the whole tonal range at 100%. |

## Presets

Castle Night, Loading Screen, Poster Flat, Mono Hatch, Big Blocks, Free Colour, Acid Tape, Osc Plasma.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 12 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
