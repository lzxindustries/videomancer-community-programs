# Radar

PPI radar scope: a rotating sweep with a P7 phosphor afterglow, range rings, sea clutter, blips and camera echoes.

**P12 (Power):** the transmitter power. At 0% the scope is faint, with a short dim fan, only the nearest returns and barely lit rings; at 50% it is a clear working scope; at 100% everything returns, the fan glows round most of the turn, the area behind the sweep flashes blue-white and the echoes saturate.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Range | 0–100% | Zooms the scope: a few wide range rings at 0%, many tight rings at 100%. Clutter and target blips shrink with it. |
| K2 | Gain | 0–100% | Receiver sensitivity: at 0% only strong returns show; turning up fills the scope with sea clutter and lets more of the picture return as echoes. |
| K3 | Sweep | -100–100 | The antenna turns clockwise (right of centre) or anticlockwise (left), faster toward either end, up to about 1.2 turns a second. Centre parks it and freezes the fan. |
| K4 | Persistence | 0–100% | How long the afterglow lingers behind the sweep, from a short flick at 0% to a fan that glows round most of the turn at 100%. |
| K5 | Colour | 0–100% | Phosphor colour: amber at 0%, then green, then the classic green-and-blue radar phosphor (default), up to blue-white at 100%, with blends between. |
| K6 | Camera | 0–100% | How strongly bright parts of the picture return echoes, so the subject glows faintly and is painted brightly by the sweep. 0% shows the radar alone. |
| S7 | Display | Centred / Offset | Centred: a round scope. Offset: the centre moves near the lower-left corner and the rings fan out across the whole screen. |
| S8 | Grid | Off / On | On shows the range rings and bearing lines; Off hides them. |
| S9 | Clutter | Sea / Clear | Sea: speckled sea clutter in the afterglow. Clear: no clutter. |
| S10 | Antenna | Single / Twin | Single: one sweep. Twin: two antennas back to back, with two sweep lines and two fans. |
| S11 | Source | Video / Osc | Video: the input picture returns echoes. Osc: a built-in drifting field of storm cells does instead. |
| P12 | Power | 0–100% | Transmitter power, from a faint short fan at 0% through a clear working scope at 50% to everything returning and flashing at 100%. |

## Presets

PPI Scope, Weather Front, Sea Clutter, Twin Amber, Offset Range, Full Power.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 40 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
