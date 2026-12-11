# Grist

Film grain to mezzotint: hash-grain octaves, pores and one develop comparator re-render the video as stipple.

**P12 (Develop):** how hard the grain is developed. At 0% it is light film grain over the picture; raising the slider pushes the grain harder until, at 100%, the picture is re-drawn entirely as black-and-white stipple, a mezzotint (in colour mode, coloured stipple on black).

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Fine | 0–100% | Amount of fine, pixel-sized grain. With Develop high, it sets how much of the stipple is a fine spray. |
| K2 | Coarse | 0–100% | Amount of coarse, blotchy grain. With Develop high, it clumps the stipple like aquatint. |
| K3 | Block | 8–64px | Size of the coarse grain blotches, from 8 to 64 pixels. |
| K4 | Response | 0–100% | At 0% the grain falls evenly everywhere; turning up concentrates it in the mid-tones. |
| K5 | Pits | -100–100% | Centre adds nothing. Turning left digs dark pits into the picture; turning right raises bright sparkles. |
| K6 | Exposure | 0–100% | Exposure of the print: darker to the left, lighter to the right. |
| S7 | Animate | Off / On | Off: the grain is frozen like an etching. On: it moves like living film grain. |
| S8 | Soft | Off / On | On softens the grain into blurred clumps, with smooth blocks and blob-shaped pits. |
| S9 | Mono | Off / On | Off keeps the picture's colour; On prints in black and white. |
| S10 | Etch | Off / On | On posterises the picture into flat bands with dithered edges. |
| S11 | Invert | Off / On | On prints a negative image. |
| P12 | Develop | 0–100% | Light film grain at 0% up to a hard black-and-white mezzotint at 100%. |

## Presets

Film Stock, Mezzotint, Concrete, Corroded, Star Dust, Etched Print.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 20 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
