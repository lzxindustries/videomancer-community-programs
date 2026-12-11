# Riley

Op-art bands riding a chirped travelling wave; video sets the line weight. Fold them over into moire.

**P12 (Fold):** how deep the wave bends the bands. At 0 they are ruled straight lines; around the default the field ripples like Riley's "Current"; past about 60% the bands turn over on themselves; at 100% they fold into a moire of eyes and islands.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Scale | 0–100% | Band spacing, from many fine bands to a few broad ones. The wavelength grows with it. |
| K2 | Colour | Ink / Paper / Bauhaus / Vega / Outrun / Ultra / Ocean / Ice / Moss / Citrus / Terra / Ember / Gold / Candy / Mint / Plum | Chooses one of 16 colour palettes, from black-and-white Ink and Paper to coloured sets. |
| K3 | Weight | 10–90% | Thickness of the bands, from thin lines with wide gaps to thick bands with thin gaps. |
| K4 | Rate | -100–100 | Speed and direction of the wave travelling along the bands. Still at the centre; faster towards either end, from one cycle a minute up to two cycles a second. |
| K5 | Spread | 0–100% | How much each band's wave is shifted from its neighbour's. Low gives slanting crests; high puts neighbouring bands in opposition, a woven standing figure. In Radial it moves the centre of the rings. |
| K6 | Camera | 0–100% | How strongly the picture swells the bands: bright areas thicken them until only hairline gaps remain, so the subject appears like an engraving. At 0 the band weight is even. |
| S7 | Wave | Smooth / Zigzag | Smooth uses a sine wave. Zigzag uses a triangle wave for sharp chevrons. |
| S8 | Field | Linear / Radial | Linear runs the wave along the bands. Radial makes a pond: a calm centre with rings that crowd outwards. |
| S9 | Bands | Duo / Quad | Duo draws every band in one colour. Quad steps the bands through three colours and a gap. |
| S10 | Axis | Across / Down | Across gives horizontal bands; Down gives vertical bands. |
| S11 | Source | Video / Osc | Video lets the input picture swell the bands; Osc uses a built-in drifting pattern of large diamonds instead. |
| P12 | Fold | 0–100% | Wave depth, from straight lines to bands that fold over into moire. |

## Presets

Current, Fall, Cataract, Chevrons, Pond, Moire.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 36 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
