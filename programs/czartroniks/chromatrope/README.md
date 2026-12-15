# Chromatrope

Two painted glass discs turned against each other by a crank: the paints mix like stacked gels under black leading.

**P12 (Twist):** winds the two discs' patterns in opposite directions. At 0 straight spokes lie over petals; at 50% the bands cross in curved lens shapes; at 100% they wind into a tight double vortex.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Disc A | Spokes / Petals / Rings / Waves / Star / Chequer / Spiral / Log Spiral | The pattern painted on the first disc: Spokes, Petals, Rings, Waves, Star, Chequer, Spiral or Log Spiral. |
| K2 | Disc B | Spokes / Petals / Rings / Waves / Star / Chequer / Spiral / Log Spiral | The pattern painted on the second disc, from the same eight choices. |
| K3 | Scale | 0–100% | Size of both discs' bands, from a few broad bands to many fine ones. |
| K4 | Paint | Primary / Victorian / Jewel / Sepia | The set of glass paints: Primary, Victorian, Jewel (with opaque black bands) or Sepia. |
| K5 | Crank | -100–100 | Turns the crank that rotates the two discs against each other, one way or the other. Stopped at the centre, faster towards the ends; the slide keeps its slow turn either way. |
| K6 | Camera | 0–100% | How strongly the picture cuts into the slide: dark areas show both discs, mid tones one disc, light areas clear glass, and the bands bend round the subject. At 0 the plain slide. |
| S7 | Lines | Fine / Bold | Width of the black leading lines between the bands: Fine or Bold. |
| S8 | Discs | Pair / Single | Pair shows both discs; Single shows the first disc alone. |
| S9 | Light | Gel / Glow | Gel multiplies the paints like stacked coloured glass. Glow adds them like two overlapping lanterns, softer and lighter. |
| S10 | Frame | Full / Lantern | Full fills the screen with the slide. Lantern shows it as a round, vignetted slide on black. |
| S11 | Source | Video / Osc | Video lets the input picture cut the slide; Osc uses two built-in drifting patterns instead. |
| P12 | Twist | 0–100% | Winds the two discs against each other, from straight spokes to a double vortex. |

## Presets

Init, Vortex, Jewel Star, Lantern, Two Lanterns, Log Spiral, Leading.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 84 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
