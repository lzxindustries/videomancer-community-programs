# Sugarcoat

Video re-rendered as candy: clean, steady layers filled with drawn chocolate, cookies, frosting, jellies and sweets.

**P12 (Variety):** how many different candies fill the picture: at the bottom the picture splits into two big candy regions, and sliding up adds levels until, at the top, all 8 brightness levels are out (with Map on Chroma, up to 16 candies).

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Theme | Candy Shop / Bakery / Chocolate / Frosting / Liquorice / Pastel / Gummy / Peppermint | Which candies are in the case: Candy Shop, Bakery, Chocolate, Frosting, Liquorice, Pastel, Gummy or Peppermint, each with its own set of drawn sweets from dark to light. |
| K2 | Sprinkles | 0–100% | Scatters sprinkles over everything, from a few at 0% to a full dusting at 100%. |
| K3 | Scale | 0–100% | Size of every candy, zooming smoothly from 1x to 16x. |
| K4 | Shade | 0–100% | How much of the picture's light and dark the candy keeps. At 0% every candy shows in its own colours. |
| K5 | Level | -100–100% | Shifts the picture's brightness before it is sorted into candies: left gives more of the dark candies, right more of the light ones. The centre leaves it unchanged. |
| K6 | Gloss | 0–100% | Strength of the shading, highlights and embossed edges. At 0% the candy is flat, like cut paper. |
| S7 | Lines | Off / On | On draws a thin black line where one candy meets the next; Off shows just the filled regions. |
| S8 | Split | Fixed / Adaptive | Fixed splits the picture into equal brightness steps; Adaptive sets the steps so each candy covers about the same area of the picture. |
| S9 | Bank | A / B | Switches to a second helping of each theme: the same idea with different candies. |
| S10 | Angle | Straight / Bias | Bias turns every candy 45 degrees; Straight keeps them upright. |
| S11 | Map | Chroma / Luma | Chroma gives coloured areas a candy of their own hue and grey areas one by brightness; Luma picks candies by brightness only, keeping all the picture's light and dark. |
| P12 | Variety | 2–8 | How many different candies fill the picture, from 2 to 8 brightness levels. |

## Presets

Candy Shop, Bakery Case, Chocolate Box, Birthday Cake, Gummy Bias, Cut Paper.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 84 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
