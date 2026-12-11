# Flute

Rings or stripes seen through reeded glass: each flute is a lens. Power squeezes, flattens or flips the copies.

**P12 (Power):** the strength of each glass flute's lens. The middle is flat glass: the plain scene behind thin grooves. Up from there, each flute shows a wider slice of the scene squeezed into it, as repeating copies; down from there the copies flatten into solid bars and then flip over.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | X | -100–100% | Moves the rings or stripes left and right behind the glass, showing the lens parallax. Centred in the middle. |
| K2 | Y | -100–100% | Moves the rings or stripes up and down behind the glass. |
| K3 | Period | 0–100% | Spacing of the rings or stripes, from very wide to fine. |
| K4 | Flutes | 0–100% | Width of each glass flute, from narrow reeds to wide panels. |
| K5 | Angle | -90–90deg | Direction of the flutes, turning from -90 to +90 degrees. Vertical at the middle. |
| K6 | Camera | 0–100% | How strongly the picture bends the rings or stripes, which swerve around the subject. At 0 the lines are undisturbed. |
| S7 | Glide | Off / On | On eases the knobs smoothly to new settings. Off follows them directly. |
| S8 | Scene | Rings / Stripes | The scene behind the glass: concentric rings or diagonal stripes. |
| S9 | Shade | Flat / Shade | Flat draws plain black and white. Shade shades each flute like a glass rod, dimming towards its grooves. |
| S10 | Weight | Bold / Fine | Bold draws equal black and white bands (in Shade, four flat steps). Fine draws thin lines (in Shade, a smooth gradient). |
| S11 | Source | Video / Osc | Video lets the input picture bend the lines; Osc uses a slow built-in drifting pattern instead. |
| P12 | Power | -100–100% | Lens power. Flat glass in the middle; up squeezes repeating copies into each flute, down flattens them into bars and then flips them. |

## Presets

Reeded, Flat Glass, Sawtooth, Glass Rods, Miniatures, Bars.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 44 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
