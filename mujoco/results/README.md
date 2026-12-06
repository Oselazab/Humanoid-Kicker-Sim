# GPU tuning runs (RTX 4050 Laptop GPU, MuJoCo Warp)

| Run | Candidates | GPU time | Command |
|---|---|---|---|
| Kick search (nominal model) | 49,152 | 6 min | `gpu_search.py kick 0` |
| Walk search (8 steps) | 40,960 | 11 min | `gpu_search.py gait 0` |
| Kick robust tuning (13 model variations each) | 8,192 × 13 = 106,496 sims | 13 min | `gpu_refine.py kick kick_right.json + 2 search winners` |
| Walk robust tuning (6, 8, 10, 12 steps each) | 8,192 × 4 = 32,768 sims | 10 min | `gpu_refine.py gait walk.json + 3 search winners` |

The earlier CPU tuning used about 2,600 candidates per search and a 150-step hill climb for the robust kick.

## Findings (all numbers re-checked on the CPU)

- The nominal searches find kicks and walks that score higher on the perfect model but are
  fragile: new kicks stayed up in 45 to 59 of 64 model variations, against 63 of 64 for
  `kick_right.json`. New walks fail at some walk lengths.
- Robust kick (`kick_right_gpu.json`): refine score 4.29 against 4.14, ball 2.03 m against
  2.00 m, foot slip 2.8 cm against 6.9 cm, ends upright (0.2° against 5.0°). But it stays up
  in 58 of 64 random model variations against 63 of 64, so it is tuned to the 13 variations
  it was scored on. `kick_right.json` stays the default.
- Robust walk (`walk_gpu.json`): 0.92 m in 12 steps against 0.57 m (longer strides), but
  each step takes longer, so it is slower over time (0.094 m/s against 0.108 m/s), and it
  drifts 16 cm sideways in 12 steps against 1 cm. `walk.json` stays the default.

Next step for a real gain: score the robust kick on more variations (for example 64 per
candidate, which the GPU can afford), and score the walk on speed (m/s) and sideways drift.
