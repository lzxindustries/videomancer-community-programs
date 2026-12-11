# Rutt Etra XY

Rutt-Etra scan processor displaced on both axes: slant, wire mesh, woven lines, or luma zoom.

**P12 (Relief):** the relief: how far brightness pushes the lines. At the bottom the scan lines lie flat, and sliding up lifts the picture into an ever deeper landscape of displaced lines.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Scan Lines | 0–100% | Number of scan lines; turning it clockwise makes them denser. |
| K2 | Thickness/Glow | 1–8 | Thickness of the lines; from about 3 up, a glow halo fades in around them. |
| K3 | Line Color | White / Green / Amber / Cyan / Magenta / Video / Fire / Terrain | Colour of the lines: White, Green, Amber, Cyan or Magenta; Video takes the picture's own colours, Fire and Terrain tint the lines by brightness. |
| K4 | Contrast | 0–200% | Contrast of the input before it pushes and shades the lines; higher settings give deeper relief and stronger shading. |
| K5 | Mode | Mesh < / Slant << / Slant < / Classic / Slant > / Slant >> / Mesh > / Weave / Zoom | How the lines are pushed: Classic pushes them straight down; Slant pushes them diagonally left or right (one or two steps); Mesh adds rungs between the lines for a wire mesh; Weave adds a second set of vertical lines pushed sideways and woven over the first; Zoom pushes every point out from the centre by its brightness. |
| K6 | Smoothing | 0–100% | Smoothing along the scan lines, from nervous and jagged to flowing. |
| S7 | Peaks | Bright / Dark | Bright makes bright areas rise; Dark makes dark areas rise instead. In Zoom, Dark zooms the bright areas and Bright zooms the dark ones. |
| S8 | Hidden Line | Off / On | Off draws see-through lines; On lets nearer lines hide the ones behind, like a solid landscape. |
| S9 | Shading | Banded / Luma | Banded shades the lines in two levels and draws nothing where the picture is black; Luma shades by brightness and draws lines everywhere, including dim ones over black. |
| S10 | Roll | Run / Freeze | Run lets the line grid drift slowly; Freeze holds it in place. |
| S11 | Input | Positive / Negative | Positive uses the input as it is; Negative inverts it before it pushes the lines. |
| P12 | Relief | 0–100% | Relief: how far brightness pushes the lines, from flat scan lines to deep, dramatic displacement. |

## Presets

Woven Net, Wire Mesh, Sidelong, Classic, Lean Fire, Luma Zoom.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 16 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
