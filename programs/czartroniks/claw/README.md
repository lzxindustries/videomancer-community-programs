# Claw

Arcade claw machine through the glass: gantry claw, heaped pile of video-toy prizes, acrylic chute, chasing bulbs

**P12 (Cable):** lowers and raises the claw. Slide down to drop it into the pile, up to lift it back out.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Gantry X | 0–100% | Moves the claw's gantry left and right; it glides to the new position. |
| K2 | Depth | Front / Middle / Back | Which row of the pile the claw reaches into: Front, Middle or Back. The claw looks smaller the further back it reaches. |
| K3 | Grip | 0–100% | How forgiving the grab is. Low means the claw must be right over a prize to catch it. |
| K4 | Speed | 0–100% | How quickly the gantry and cable glide to where the controls send them. |
| K5 | Cabinet | Classic / Neon / Jackpot / Vaporwave / Mint / Studio | The cabinet's colour scheme: Classic, Neon, Jackpot, Vaporwave, Mint or Studio. |
| K6 | Rig Odds | 0–100% | With the machine Rigged, the chance that a grabbed prize slips out of the claw on the way up. |
| S7 | Drop | A / B | Flip it to close or open the claw by hand. Close over a prize to grab it; open over the chute to win it, or anywhere else to drop it back into the pile. |
| S8 | Mode | Manual / Auto | Manual lets you play. Auto makes the machine play itself, grabbing random prizes and dropping them in the chute. |
| S9 | Grab | Auto-close / Manual | Auto-close opens the claw as it drops and closes it by itself as soon as a prize is in reach. Manual leaves closing to you with the Drop switch. |
| S10 | Video | Off / On | On shows your input video on the back wall of the cabinet. |
| S11 | Rigged | Honest / Rigged | Honest plays fair. Rigged sometimes lets a grabbed prize slip at a random height and tumble back into the pile; the odds are set by Rig Odds. |
| P12 | Cable | 0–100% | Lowers and raises the claw. |

## Presets

Classic, Neon Grab.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 20 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
