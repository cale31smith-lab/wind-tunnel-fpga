# 3D-printed wind tunnel: final models

These are the exact files we printed and assembled. Every STL is watertight and already oriented for printing. Don't rotate them.

![Exploded view](exploded_view.png)

*Seen from the window side: air enters on the right and the fan pulls it right → left.*

## Parts (print one of each)

| File | Part | Size on bed (mm) | PLA | Slicer preset |
|---|---|---|---|---|
| `stl/01_inlet.stl` | Flanged bellmouth inlet, 2.4 mm wall | 158 × 158 × 122 | ≈ 220 g | No-socket + 5 mm brim |
| `stl/02_honeycomb.stl` | Honeycomb: 12 mm cells, 0.85 mm walls, 20 mm long | 130 × 130 × 20 | ≈ 74 g | No-socket + 5 mm brim, Z-hop 0.4, avoid crossing walls, walls 80/100 mm/s |
| `stl/03_screen_section.stl` | Settling duct (static pressure tap on top) | 137 × 137 × 64 | ≈ 66 g | Socket |
| `stl/04_contraction.stl` | 130 → 60 mm contraction (ratio 4.69) | 137 × 137 × 164 | ≈ 123 g | Socket + **8 mm brim**, fan ≤ 60 % |
| `stl/05_test_section_window.stl` | 60 × 60 × 190 mm test section, 150 × 40 mm window | 67 × 67 × 214 | ≈ 69 g | Socket |
| `stl/06_diffuser_A.stl` | Diffuser, part 1 | 90 × 90 × 147 | ≈ 61 g | Socket |
| `stl/07_diffuser_B.stl` | Diffuser, part 2 (→ Ø116 round) | 118 × 118 × 147 | ≈ 75 g | Socket |
| `stl/08_fan_mount.stl` | 120 mm fan plate, Ø4.5 holes on 105 mm | 122 × 122 × 37 | ≈ 47 g | Socket |
| `stl/09_saddle_inlet.stl` | Saddle under the inlet | 151 × 83 × 12 | ≈ 47 g | No-socket |
| `stl/10_saddle_test.stl` | Saddle under the test section | 78 × 99 × 12 | ≈ 43 g | No-socket |
| `stl/11_saddle_fan.stl` | Saddle under the fan | 136 × 65 × 12 | ≈ 47 g | No-socket |
| `stl/12_airfoil_SD7037_half.stl` | Test wing: SD7037, 25.4 mm chord, 38.1 mm span | 25 × 3 × 38 | ≈ 2 g | No-socket + 5 mm brim (stands on a tip) |
| `stl/13_airfoil_tab.stl` | Pivot tab, glued into the wing | 7 × 10 × 2.4 | < 1 g | Same plate as 12 |
| `stl/14_sting_adapter.stl` | Fork that bolts to the test-section floor | Ø16 × 28 | ≈ 3 g | Same plate as 12 |

**Total ≈ 0.88 kg PLA.**

## Slicer presets (Orca-Flashforge, 0.4 mm nozzle, PLA)
Layer 0.2 mm, first layer 0.25 mm, supports **off**, wall generator **Arachne**, textured PEI at 65 °C first layer / 60 °C after, part fan off for the first 5 layers.

| | Socket preset | No-socket preset |
|---|---|---|
| Wall loops | 4 | 6 |
| Elephant-foot compensation | 0.15 mm (keeps the sockets to size) | 0 |
| Brim | 5 mm outer | Off unless noted above |
| Speeds | First layer 40 mm/s ×3 layers, outer wall 120, inner wall 200 | Default |

## Hardware
| Item | Qty | Use |
|---|---|---|
| Noctua NF-P12 redux-1700 PWM + its 4 screws | 1 | Fan on 08 |
| M3 × 12 screw + M3 nut | 1 | Wing pivot (through the fork and tab) |
| M5 × 12 cap screw | 1 | Up through the 05 floor hole into the adapter |
| 2 mm clear acrylic, **170 × 50 mm** | 1 | Window on 05 (packing tape around all edges) |
| Black electrical tape | — | One wrap over every joint |
| Super glue | — | Tab into wing |

## Assembly (air path)
02 slides into 01 and rests on the ledge → 03 → 04 → 05 (window toward you, small tap holes up) → 06 → 07 → 08 → fan, with its frame arrow pointing **away** from the tunnel. Saddles: 09 under the straight part of the inlet, 10 under the middle of the test section, 11 under the fan. Each part's plain end slides into the next part's socket (0.30 mm clearance per side). Tape over the tap holes on 03 and 05 if no pressure sensor is connected.

Wing: round leading edge toward the inlet; pivot at quarter chord. Angle of attack = how much higher the leading edge sits than the trailing edge: 5° ≈ 2.0 mm, 10° ≈ 4.2 mm. Keep ≤ 10° (blockage).

## Regenerating the models
- `tunnel_cad.py` builds parts 01 and 03–11 from the PARAMETERS block (`pip install manifold3d numpy`, then `python tunnel_cad.py`). The honeycomb in `stl/` uses cell 12, wall 0.85, length 20 mm, frame 1.6 mm. Set `HONEY_CELL`, `HONEY_WALL`, and `HONEY_L` to those values to regenerate it.
- `airfoil_mount.py` builds parts 12–14 (`adapter_v2()` is the printed adapter) from `source/SD7037_with_mount_final.stp`, our original full-size wing from the Thermofluids lab, scaled 0.5×.
