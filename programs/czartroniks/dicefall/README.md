# Dicefall

Many small numbered dice tumbling down the screen, in random colours or the input video. Knobs: count, tumble, light, size.

**P12 (Fall):** how fast the dice fall down the screen, from a slow drift at 0 to a quick tumble at 100%. They never stop completely.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Count | 0–100% | How many dice are on screen: up to 20 at HD, fewer at SD. |
| K2 | Tumble | 0–100% | How fast the dice spin as they fall. At 0 they stop spinning but keep falling. |
| K3 | Light | 0–100% | Moves the light on the dice from raking in from the left to raking in from the right. |
| K4 | Size | 4–11% | Size of each die, as a share of the screen height. Smaller dice fit more of them on screen. |
| S7 | Dice | d20 / Mix | d20 makes every die a twenty-sided die. Mix gives a random mix of d4, d6, d8, d10 and d20. |
| S8 | Backdrop | Gray / Black | What sits behind the dice: a soft gray gradient, or plain black. |
| S9 | Colour | Dice / Video | Dice gives each die a random colour. Video fills the dice with the incoming picture, shaded by their light, with black numbers. |
| P12 | Fall | 0–100% | Fall speed, from a slow drift to a quick tumble. |

## Presets

Init.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 12 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
