# Argand

A moving rational function in domain colouring: a twelve-colour conformal checker spiralling into every zero.

**P12 (Spread):** how far apart the zeros sit. At 0 they all merge at the centre into one clean vortex with four colour arms; turned up they spread out into separate pinwheels until, at 100%, they are flung across the whole screen.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Mode | Roots / Dipoles / Mobius / Lattice / Flower / Blaschke / Swarm / Galaxy | The arrangement of pinwheels (zeros) and counter-wound vortices (poles). Roots: six zeros and two poles. Dipoles: zero-pole pairs. Mobius: one of each, like two eyes. Lattice: zeros on a grid with poles between. Flower: zeros on a ring round a central pole. Blaschke: zeros inside a circle mirrored by poles outside. Swarm: a random scatter. Galaxy: zeros and poles along two spiral arms. |
| K2 | Poles | 0–100% | Strength of the poles, from shallow dimples with no rings to deep wells of tight rings. |
| K3 | Grid | 0–100% | Ring spacing, from a few broad bands to a fine lattice of small squares. |
| K4 | Twist | -100–100 | Winds the pattern into spirals, either way. At the centre the rays are straight and the rings round. |
| K5 | Zoom | 0–100% | Zoom, from the whole arrangement small in the middle to one vortex filling the screen. |
| K6 | Camera | 0–100% | How strongly the picture prints into the checker: brighter areas flip and recolour tiles, so the subject appears as a watermark. At 0 the pattern is clean. |
| S7 | Draw | Colour / Ink | Colour fills the tiles with colour. Ink draws only the grid, as dark lines on paper. |
| S8 | Grid | Checker / Phase | Checker draws rings and rays as a checkerboard. Phase drops the rings, leaving twelve broad colour sectors. |
| S9 | Palette | Dusk / Enamel | Colour scheme: Dusk (indigo, rose, amber, cream and teal) or Enamel (navy, teal, cream, coral, plum and gold). |
| S10 | Depth | Flat / Shade | Flat colours each tile evenly. Shade darkens every ring toward its zero, so each vortex looks like a staircase going down. |
| S11 | Source | Video / Osc | Video prints the input picture into the checker; Osc uses slowly rolling built-in rings instead, sending waves of flipped tiles across. |
| P12 | Spread | 0–100% | Spreads the zeros, from one vortex to pinwheels across the whole screen. |

## Presets

Init, One Vortex, Scattered, Flower, Galaxy, Enamel Lattice, Phase Eyes.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 40 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
