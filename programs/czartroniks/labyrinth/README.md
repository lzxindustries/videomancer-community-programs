# Labyrinth

Turing labyrinth in black and white: zebra stripes that branch and reconnect. Video turns it into a halftone.

**P12 (Growth):** how many waves make up the pattern, faded in one after another. At 0 a single wave gives straight stripes; at 25% a wavy checker of blobs; at 50% hexagonal spots and honeycomb; at 100% all eight waves form the full branching labyrinth.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | X | -100–100% | Pans across the pattern left and right, into new territory that never repeats. |
| K2 | Y | -100–100% | Pans across the pattern up and down. |
| K3 | Period | 0–100% | Stripe width, from fine stripes to broad ones. |
| K4 | Balance | -100–100% | Balance between black and white. At one end black spots on white like a leopard, in the middle an even labyrinth, at the other end white spots on black. |
| K5 | Drift | -100–100% | Speed and direction at which the maze slowly morphs, branching and reconnecting in place. Still at the centre; faster towards either end. |
| K6 | Camera | 0–100% | How strongly the picture sets the pattern: dark areas turn black with white dots, bright areas white with black dots, so the subject appears as a halftone. At 0 the pattern is clean. |
| S7 | Glide | Off / On | On eases the knobs smoothly to new settings. Off follows them directly. |
| S8 | Order | Free / Crystal | Free gives irregular, organic stripes. Crystal spaces the waves evenly into symmetric quasi-crystal rosettes. |
| S9 | Edge | Fill / Contour | Fill fills the stripes white. Contour draws only their outlines, as maze walls. |
| S10 | Weight | Bold / Fine | Bold draws white stripes on black. Fine draws thinner black stripes on white, or thin black lines like a fingerprint with Contour. |
| S11 | Source | Video / Osc | Video lets the input picture set the pattern; Osc uses a built-in drifting diamond pattern instead. |
| P12 | Growth | 0–100% | Number of waves, from straight stripes through honeycomb spots to the full labyrinth. |

## Presets

Labyrinth, Fingerprint, Maze, Leopard, Turing Hex, Rosette.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 28 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
