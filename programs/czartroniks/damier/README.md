# Damier

Op-art checkerboards: 16 square patterns, mirror folds, travelling waves, and rings that tighten into moire

**P12 (Resonance):** fills each square with concentric rings in its own shape: square rings on the plain checker, circles on Vega dots, arcs on Truchet. At 0 the squares are untouched; the rings appear at the corners and multiply inward until, at 100%, they sit about 17 px apart and shimmer into moire.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Layout | Classic / Vega / Albers / Harlequin / Pinwheel / Chevron / Truchet / Weave / Bullseye / Fractal / Quartered / Mosaic / Rings / Zebra / Robe / Shimmer | Chooses one of 16 arrangements of the squares: plain checker, Vega dots, nested squares, diamonds, pinwheels, chevrons, Truchet arcs, weave, bullseyes, fractal sub-checkers and more. |
| K2 | Scale | 0–100% | Square size, from 8 to 256 px at 1080p. |
| K3 | Wave | 0–100% | How far the travelling waves bend the checkerboard. Past the middle a second wave crosses the first. |
| K4 | Angle | 0–360deg | Turns the whole checkerboard round; the waves turn with it. |
| K5 | Speed | 0–100% | Speed of everything that moves: the waves, drift, spin and size pulses. |
| K6 | Palette | Op / Riley / Vega / Kiss / Bauhaus / Memphis / Neon / Pastel / Seventies / Mondrian / Delft / Ruby / Lagoon / Sunset / Acid / Prism | Chooses one of 16 colour schemes. |
| S7 | Mirror | Off / On | On mirrors the picture left to right. With any mirror on, the checkerboard also spins. |
| S8 | Flip | Off / On | On mirrors the picture top to bottom. |
| S9 | Kaleido | Off / On | On folds the diagonal too, for an 8-fold kaleidoscope. |
| S10 | Shape | Sine / Zigzag | Wave shape: a smooth sine, or a zigzag of sharp chevrons. |
| S11 | Motion | Bend / Squeeze | Bend pushes the squares sideways to the wave's travel. Squeeze pushes them along it, bunching and stretching the rows. |
| P12 | Resonance | 0–100% | Rings inside each square, from none to a tight moire. |

## Presets

Vega Dots, Riley Current, Squares Move, Kaleidoscope, Targets, Kiss Robe, Truchet Flow, Chevron Pop.

## Technical notes

- Program type: synthesis; core `yuv444_30b`.
- Input-to-output latency: 40 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
