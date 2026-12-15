# Haywire

Analog glitch box: echo lines radiate from edges, peaks blow out into snow, P12 instability tears it apart.

**P12 (Instability):** how badly the signal breaks down. At 0 the picture is rock steady; turning it up adds line jitter, a rolling hum bar, torn bands, colour slip and snow, until at 100% the picture is torn, rolling, scattered and snowy.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Drive | 0–100% | Picture gain, from a quarter to four times brightness (the middle leaves it unchanged). Pushed up, the bright peaks blow out into snow. |
| K2 | Trigger | 0–100% | How easily edges in the picture launch echo lines. Turn it up for more contours throwing echoes. |
| K3 | Spacing | 0–100% | Distance between the echo lines, from about 6 to 160 px. |
| K4 | Ring | 0–100% | How far each train of echoes runs before it fades, from a few pixels to across the whole screen. |
| K5 | Bend | 0–100% | Lets brightness bend the echoes, so they bunch up in bright areas and snake. |
| K6 | Chaos | 0–100% | How often the lines jump and slide (between moves they hold still; at 0 they never move), and how much they wander, break up and vary in thickness. |
| S7 | Colour | Natural / Psyche | Natural keeps the picture's own colours. Psyche maps brightness to rainbow colours that slowly drift. |
| S8 | Picture | Full / Dim | Full shows the picture at full strength. Dim lowers it so the echo lines dominate. |
| S9 | Sync | Hard / Soft | Hard restarts the echo lines at every edge, so each echo copies the edge's shape. Soft lets them run freely and edges only relight them. |
| S10 | Smear | Off / On | On makes bright areas smear and trail to the right, carrying their colour. |
| S11 | Invert | Off / On | On inverts the picture's brightness before the effect. |
| P12 | Instability | 0–100% | Signal breakdown, from rock steady to torn, rolling, scattered and snowy. |

## Presets

Default, Rainbow Melt, Snake Charmer, Meltdown.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 24 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
