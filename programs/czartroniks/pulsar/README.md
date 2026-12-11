# Pulsar

Stacked scope traces with hidden lines: a pulsar ridgeline plot that travels toward you.

**P12 (Burst):** how high the burst rises. At 0% the traces are flat ruled lines; raising the slider lifts them into peaks that overlap and hide the traces above, until at 100% they tower and the whole plot races toward you.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Lines | 0–100% | Number of stacked traces, from 16 widely spaced lines to 83 tightly packed ones. |
| K2 | Colour | 0–100% | Colour of the traces: white at 0%, then pale tints, then full colour by height (blue baselines to white-hot peaks) around the middle, and a slow rainbow that rides the traces at the top. |
| K3 | Envelope | 0–100% | Width of the burst of peaks, from a narrow central ridge to the full width of the screen. |
| K4 | Speed | -100–100 | The traces travel toward you (right of centre) or away (left), faster toward either end. Centre holds them still. |
| K5 | Rough | 0–100% | Character of the peaks, from smooth swells at 0% to jagged noise at 100%. |
| K6 | Camera | 0–100% | How strongly the brightness of the picture lifts the traces, so the subject stands up as a relief. 0% leaves the traces to the burst alone. |
| S7 | Fill | Black / Glow | Black: the area under each trace is black, hiding the lines behind. Glow: a coloured glow fades down under each trace. |
| S8 | Burst | One / Twin | One: a single burst of peaks. Twin: two narrower bursts side by side. |
| S9 | Tilt | Flat / Perspective | Flat: evenly spaced traces. Perspective: the traces spread out toward the bottom of the screen, as if seen at an angle. |
| S10 | Paper | Off / On | On turns the picture into dark inks on warm paper. |
| S11 | Source | Video / Osc | Video: the input picture lifts the traces. Osc: a built-in drifting diamond pattern does instead. |
| P12 | Burst | 0–100% | Height of the peaks, from flat ruled lines at 0% to towering overlapping peaks racing forward at 100%. |

## Presets

Pulsar, CP 1919, Glow Range, Flyover, Twin Ink, Rainbow Swell.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 24 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
