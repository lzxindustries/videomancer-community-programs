# Cuttle

Cuttlefish skin: three layers of pigment sacs open over iridescent cells as dark clouds pass; the camera opens the sacs.

**P12 (Display):** how agitated the skin is. At 0% it is relaxed and pale with rainbow patches; around the middle it shows a resting display; at 100% every sac is open, the clouds race and flashes snap the sacs shut.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Clouds | 0–100% | Turns the direction the dark clouds and flashes sweep across the skin; with Clouds on Rings, it moves the point the rings spiral out from. |
| K2 | Layers | 0–100% | Balance of the pigment layers: a yellow-and-red skin with the brown sacs held small at 0%, a dark skin with the brown sacs wide open at 100%. |
| K3 | Cell Size | 0–100% | Size of all the sacs together, from fine skin to big sacs. |
| K4 | Skin | Cuttlefish / Octopus / Squid / Reef | The skin and pigment colours: Cuttlefish (cream with shimmering patches), Octopus (pinker and redder), Squid (cooler and paler), or Reef (golden skin with blue rings). |
| K5 | Wave | -100–100 | Speed and direction of the passing clouds; near the centre they drift slowly. |
| K6 | Camera | 0–100% | How far the picture opens the sacs: dark parts open the brown sacs, mid tones the red, highlights the yellow, so the subject is drawn in pigment. 0% shows the bare skin. |
| S7 | Clouds | Bands / Rings | Bands: clouds sweep across in straight bands. Rings: clouds spiral out from a point. |
| S8 | Leucophores | Off / On | On adds small white spots that brighten the skin around them; Off removes them. |
| S9 | Light | Reflected / Backlit | Reflected: rich, deep pigment. Backlit: lighter, glassy colours, as if lit from behind. |
| S10 | Edge | Soft / Keyed | Soft: graded sacs with a dark core and rim. Keyed: flat, hard-edged discs. |
| S11 | Source | Video / Osc | Video: the input picture opens the sacs. Osc: travelling bands open them instead. |
| P12 | Display | 0–100% | From a relaxed pale skin at 0% through a resting display to every sac open with racing clouds and flashes at 100%. |

## Presets

Init, Hunting, Octopus Rings, Squid Glass, Reef Rings, Keyed Discs, Relaxed.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 64 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
