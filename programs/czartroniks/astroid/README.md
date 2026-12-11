# Astroid

Sixteen ellipses with a + b constant weave a four-pointed astroid star in greys; it slides, turns and fans into a rosette.

**P12 (Fan):** fans the ellipses apart by turning each one: at 0% they form the pure four-pointed star, rising settings twist the points into a pinwheel, 50% gives a round rosette, and 100% a dense round lace of crossing ellipses.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | X | -100–100% | Moves the star's centre left and right. |
| K2 | Y | -100–100% | Moves the star's centre up and down. |
| K3 | Scale | 0–100% | Size of the figure: a small star at 0%, its side points touching the screen edges at 50%, and the inner weave filling the screen at 100%. |
| K4 | Count | 0–100% | How many ellipses make up the weave: 6, 8, 12 or 16. Fewer ellipses give a bolder, more open star. |
| K5 | Drift | -100–100% | Slides the family of ellipses so each one morphs into the next while the star slowly turns. The centre holds it still; either side runs it in opposite directions, faster toward the ends. |
| K6 | Camera | 0–100% | How far the input picture bends every ellipse, pulling the edges in where the picture is bright. At 0% you see the clean star; at 100% the subject's silhouette is woven into the bands. |
| S7 | Glide | Off / On | On: knob moves ease smoothly into place. Off: the picture follows the knobs immediately. |
| S8 | Law | Ladder / Area | Ladder weaves the four-pointed astroid star; Area changes the family so the outline becomes four curved arms, a cross of lenses. |
| S9 | Tone | Grey / Ink | Grey shades the overlapping ellipses in four stepped greys; Ink makes a black and white curved checkerboard. |
| S10 | Weight | Bold / Fine | Bold draws filled, see-through ellipses; Fine draws only their outlines, like a textbook drawing with the star as a bright envelope. |
| S11 | Source | Video / Osc | Video bends the ellipses from the live input; Osc uses a built-in drifting pattern instead, so the star bulges and pinches in moving lobes. |
| P12 | Fan | 0–100% | Fans the ellipses apart: the pure star at 0%, a twisting pinwheel, a round rosette at 50%, and a dense lace rosette at 100%. |

## Presets

Trammel, Pure Star, Rosette, Hyperbolae, Textbook, Ink Lace.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 40 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
