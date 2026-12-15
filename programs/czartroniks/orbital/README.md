# Orbital

Hydrogen orbitals: banded probability clouds, warm and cool signed lobes, black nodal lines, beating superpositions.

**P12 (Excite):** excites the atom by mixing in the next state: at 0% the orbital is nearly pure with a faint beat, at 50% it sloshes strongly from side to side, and at 100% the lobes merge and split into a lopsided shape that swings hard and fast.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Orbital | 1s / 2s / 2p / 3p / 3d / 4d / 4f / 5f / 5g | Picks the orbital, from the simple round 1s through 2s, 2p, 3p, 3d, 4d, 4f and 5f to the many-lobed 5g. Each one is scaled to fill the frame. |
| K2 | Zoom | -100–100 | Zooms the orbital, from a small cloud on black to its core lobes filling the screen. |
| K3 | Spin | -100–100 | Turns the cloud one way or the other; the centre stops the turn while the beat keeps going. At either end it turns about once every two seconds. |
| K4 | Bands | 0–100% | How many contour bands are drawn, from four or five broad bands per lobe to fine lace that melts into a smooth gradient. |
| K5 | Colour | Magenta / Green / Azure / Coral / Textbook / Reverse / Lime / Orchid | Recolours the lobes in eight colourings: Magenta, Green, Azure, Coral, Textbook, Reverse, Lime or Orchid. |
| K6 | Camera | 0–100% | How strongly the input picture pushes the cloud, its light and dark areas appearing in the warm and cool colours with black outlines while the orbital's core stays on top. At 0% you see the orbital alone. |
| S7 | Look | Bands / Lines | Bands fills the cloud with colour bands; Lines draws only the band edges as thin coloured contour lines. |
| S8 | Phase | Sign / Mono | Sign colours positive lobes warm and negative lobes cool; Mono colours all the lobes warm. |
| S9 | Ground | Black / Paper | Black puts the orbital on black with black nodal lines; Paper puts it on a cream ground like a textbook plate. |
| S10 | Colours | Textbook / Neon | The colour pairs: Textbook (orange and cyan) or Neon (green and magenta). |
| S11 | Source | Video / Osc | Video mixes the live input into the cloud; Osc uses a built-in drifting quilt of diamonds instead. |
| P12 | Excite | 0–100% | How strongly a second state beats into the orbital, from a nearly pure orbital to lobes that merge, split and swing hard. |

## Presets

Orbital, Sloshing 2p, Beat Climax, Contour 5g, Paper Plate, Neon Lines, Big 1s.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 44 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
