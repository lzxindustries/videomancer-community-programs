# Shadowbox

The camera rebuilt as cut-paper sheets in a deep frame, each casting a shadow on those below from a swinging lamp.

**P12 (Depth):** how deep the box is. At 0 the sheets are a flat poster with no shadows; turning it up gives longer shadows, thicker lit edges and a stronger fall-off of light, until at 100% it is a deep box.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Sheets | 2 / 3 / 4 / 5 / 6 / 7 / 8 | How many paper sheets the picture is cut into, from 2 to 8. |
| K2 | Lamp | -100–100 | Speed and direction of the lamp swinging across the top of the frame, which sweeps every shadow with it. At the centre the lamp stands still at the upper left. |
| K3 | Soft | 0–100% | Shadow softness, from hard cut-out shadows to a wide, light blur. |
| K4 | Paper | Dusk / Forest / Kraft / Pop / White / Night / Print / Pastel | The paper colours: Dusk, Forest, Kraft, Pop, White, Night, Print or Pastel. With the lamp switch on Back it sets the lamp's colour. |
| K5 | Smooth | 0–100% | How much the picture is simplified before cutting. Low keeps fine detail such as hair as cut shapes; high leaves big plain shapes. |
| K6 | Camera | 0–100% | Mix between the picture and a built-in landscape of paper hills. At 0 only the hills, at the middle the subject sinks into the hills, at 100% only the subject. |
| S7 | Order | Light near / Dark near | Which tones sit on the top sheet: Light near puts the light parts of the picture nearest, Dark near the dark parts. |
| S8 | Lamp | Front / Back | Front lights the paper from the front. Back turns it into a lightbox, with the sheets acting as filters over a lamp. |
| S9 | Edge | Cut / Torn | Cut gives clean edges; Torn gives every sheet a ragged, torn-paper edge. |
| S10 | Keyline | Off / On | On draws a thin dark ink line along every sheet edge, for a linocut look. |
| S11 | Source | Video / Osc | Video cuts the sheets from the input picture; Osc uses a built-in scene of sun and moon over a sea swell instead. |
| P12 | Depth | 0–100% | Depth of the box, from a flat poster to long shadows and strong lighting. |

## Presets

Shadowbox, Deep Box, Forest Linocut, White Relief, Lightbox, Paper Hills, Init.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 24 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
