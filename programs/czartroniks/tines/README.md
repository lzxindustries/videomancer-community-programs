# Tines

Rows of needle triangles from the edges, interleaving and sliding. The slider is their reach; video fattens them.

**P12 (Reach):** how far the needles reach across the screen. At 0 they are short teeth framing a black field; at 50% their tips meet along the middle; at 100% every needle reaches the opposite edge and the two rows interlock.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | X | -100–100% | Slides one row of needles sideways against the other. |
| K2 | Y | -100–100% | Balance between the two rows: one row grows as the other shrinks, so the line where the tips meet moves up or down. |
| K3 | Scale | 0–100% | Needle spacing, from about 60 teeth across the screen to 4. |
| K4 | Skew | -100–100% | Where each needle's point sits on its base, from a right-angled saw tooth through a symmetric needle to a saw tooth leaning the other way. |
| K5 | Drift | -100–100% | Speed and direction at which the rows slide against each other. Still at the centre; faster towards either end. |
| K6 | Camera | 0–100% | How strongly the picture fattens the needles: mid tones and highlights make the teeth fatter and longer, so the subject appears as thin teeth among fat ones. At 0 the pattern is clean. |
| S7 | Glide | Off / On | On eases the knobs smoothly to new settings. Off follows them directly. |
| S8 | Rows | Jaws / Cross | Jaws grows rows from the top and bottom edges. Cross adds rows from the left and right edges, crossing them. |
| S9 | Tone | Grey / Ink | Grey lays the rows over each other as grey films. Ink shows them in pure black and white, each row inverting the other. |
| S10 | Weight | Bold / Fine | Bold fills the needles. Fine draws each needle as an outline. |
| S11 | Source | Video / Osc | Video lets the input picture fatten the needles; Osc uses a built-in drifting pattern instead. |
| P12 | Reach | 0–100% | Needle length, from a serrated frame to needles reaching the far edge. |

## Presets

Tines, Backgammon, Saw Blades, Zip, Lattice, Wireframe.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 16 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
