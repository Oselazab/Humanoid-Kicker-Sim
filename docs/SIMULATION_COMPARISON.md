# Simulation speed and tuning results

This file compares how fast the MuJoCo tuning simulations run on three setups: the laptop CPU, the laptop GPU and a cloud machine. It also compares the original kick and walk with the ones tuned in the larger GPU runs. All runs used MuJoCo 4.1.0 and Python 3.13, in December 2026.

## 1. Machines

| | Laptop CPU | Laptop GPU | Cloud machine |
|---|---|---|---|
| Processor | Intel Core 5 210H, 8 cores / 12 threads | NVIDIA GeForce RTX 4050 Laptop GPU, 6 GB | Intel Xeon 2.3 GHz, 4 cores |
| Memory | 16 GB | 6 GB on the GPU | 15 GB |
| Software | `mujoco` (CPU) | `mujoco-warp` 4.1.0, `warp-lang` 1.20.0, CUDA 13.4 driver | `mujoco` (CPU) |
| Precision | 64-bit | 32-bit | 64-bit |

## 2. Speed benchmark

One trial is one full kick simulation, about 3.5 s of simulated time at a 0.5 ms timestep (about 7,000 physics steps). The kick parameters are drawn at random with a fixed seed, so every setup simulates the same kicks.

### Standard batch: 384 kick trials, seed 0 (`python tools/bench.py 384 0 1,8,all`)

| Setup | Time | Trials/s | vs laptop 1 core |
|---|---|---|---|
| Laptop CPU, 1 core | 136.7 s | 2.81 | 1.0x |
| Laptop CPU, 8 workers (`-j 8`) | 27.6 s | 13.9 | 4.9x |
| Laptop CPU, 10 workers | 27.6 s | 13.9 | 5.0x |
| Laptop CPU, 12 workers (all threads) | 32.0 s | 12.0 | 4.3x |
| Cloud, 1 core | 86.3 s | 4.45 | 1.6x |
| Cloud, 4 cores | 22.1 s | 17.4 | 6.2x |
| Laptop GPU, 384 at once (`tools/gpu_kick.py 384 0`) | 6.4 s | 60 | 21x |

On both CPUs the score checksum is −382.874201, so the laptop and the cloud ran exactly the same physics. Each core of the cloud machine is about 1.6 times faster than a laptop core. The laptop's 12 threads include 4 slower efficiency cores and the threads it shares between cores, so 8 to 10 workers is its best setting. Using all 12 is slower.

### Large batch: 8,192 kick trials, seed 1

| Setup | Time | Trials/s | vs laptop 1 core |
|---|---|---|---|
| Laptop CPU, 8 workers | about 590 s (estimated from 13.9 trials/s) | 13.9 | 4.9x |
| Cloud, 4 cores | 485 s | 16.9 | 6.0x |
| Laptop GPU (`tools/gpu_kick.py 8192 1`) | 84 s | 97 | 35x |
| Laptop GPU inside the tuning searches (`tools/gpu_sim.py`) | | 141 | 50x |

`gpu_kick.py` prepares the servo commands on the CPU, which takes 21 s of its 84 s. `gpu_sim.py` computes them on the GPU, which is why the searches reach 141 trials/s. The GPU is only fast with large batches (about 2,000 trials or more at once). With 384 trials it does 60/s.

The cloud's checksum for this batch is −8165.729808 and the laptop GPU's is −8173.401043. The GPU works in 32-bit floats, so its results are close to the CPU's but not identical.

### How close the GPU is to the CPU

These numbers come from 64 kicks with parameters close to the tuned kick, simulated on both:

| Quantity | Median difference | Largest difference |
|---|---|---|
| Ball speed | 0.003 m/s (0.2%) | 0.035 m/s |
| Ball distance | 1.2 mm | 47 mm |
| Largest torso tilt | 0.05° | 0.4° |
| Planted foot slip | 0.4 mm | 11 mm |

62 of the 64 trials got the same stayed-up or fell verdict. Walk distance over 8 steps matched within 6 mm. So the GPU is used to sort through candidates quickly, and the best ones are always checked again on the CPU.

### Summary

| | Trials/s | vs laptop 1 core |
|---|---|---|
| Laptop CPU, 1 core | 2.8 | 1x |
| Laptop CPU, 8 workers | 13.9 | 5x |
| Cloud, 4 cores | 17.4 | 6x |
| Laptop GPU, large batches | 97 to 141 | 35x to 50x |

The laptop GPU is about 6 to 8 times faster than the cloud machine and 7 to 10 times faster than the laptop CPU. The GPU's AI (tensor) cores are not used: physics runs on the ordinary CUDA cores, and the speed comes from simulating thousands of trials side by side.

## 3. Tuning: original vs larger GPU runs

The original tuning ran on the cloud CPU. It used random searches of about 2,600 kick candidates and 3,000 walk candidates, then a one-candidate-at-a-time hill climb for robustness (150 steps of 13 simulations each for the kick). The GPU runs below used the same scoring, with far more candidates:

| Run | Size | Laptop GPU time |
|---|---|---|
| Kick search, exact model (`gpu_search.py kick 0`) | 49,152 candidates | 6 min |
| Walk search, 8 steps (`gpu_search.py gait 0`) | 40,960 candidates | 11 min |
| Robust kick tuning (`gpu_refine.py kick`) | 8,192 candidates × 13 model variations = 106,496 sims | 13 min |
| Robust walk tuning (`gpu_refine.py gait`) | 8,192 candidates × 4 walk lengths = 32,768 sims | 10 min |

The model variations come from `tools/robustness.py`: ball position ±1 cm, friction 0.5 to 1.0, servo stiffness ±20%, servo torque 85 to 100%, up to 60 g of extra electronics, and battery position ±1.5 cm. All the results below were checked again on the CPU.

### Kick: `kick_right.json` (original) vs `kick_right_gpu.json` (GPU robust tuning)

| | Original | GPU-tuned |
|---|---|---|
| Ball distance, exact model | 2.00 m | 2.03 m |
| Peak ball speed | 1.51 m/s | 1.61 m/s |
| Ball heading | 8.4° | 7.7° |
| Planted foot slip | 6.9 cm | 2.8 cm |
| Torso tilt at the end | 5.0° | 0.2° |
| Largest torso tilt | 20.9° | 24.1° |
| Robust score on the 13 tuning variations (higher is better) | 4.14 | 4.29 |
| Stayed up, 13 tuning variations | 13/13 | 13/13 |
| Stayed up, 64 fresh random variations | **63/64** | 58/64 |
| Median ball distance when up, 64 variations | 1.92 m | 1.96 m |

The GPU-tuned kick is better on the exact model and on the 13 variations it was tuned on. It is less robust on variations it has not seen. The original stays the default.

The large nominal search, with no robustness scoring, found kicks that score higher on the exact model. They stayed up in only 45 to 59 of the 64 variations, so the extra search mostly found fragile kicks.

### Walk: `walk.json` (original) vs `walk_gpu.json` (GPU robust tuning)

| Steps | Original: forward / sideways / time | GPU-tuned: forward / sideways / time |
|---|---|---|
| 4 | 0.17 m / +2.1 cm / 2.9 s | 0.27 m / +7.2 cm / 4.4 s |
| 6 | 0.30 m / +1.6 cm / 3.5 s | 0.43 m / +8.0 cm / 5.7 s |
| 8 | 0.37 m / +1.8 cm / 4.1 s | 0.59 m / +9.9 cm / 7.1 s |
| 12 | 0.57 m / +1.4 cm / 5.3 s | 0.92 m / +15.6 cm / 9.8 s |
| 16 | 0.76 m / +0.4 cm / 6.5 s | 1.24 m / +20.2 cm / 12.4 s |
| Speed over 12 steps | **0.108 m/s** | 0.094 m/s |
| Largest torso tilt | 13.2° | 15.7° |
| Robust score (6/8/10/12 steps) | 1.48 | 2.10 |

The GPU-tuned walk takes 60% longer strides, but each step takes longer, so it is slower over time. It also drifts sideways about 1.3 cm per step. The scoring rewards distance per step, not speed or straightness. The original stays the default.

The large nominal walk search found walks that cover 0.86 to 0.95 m in 12 steps, but they fall or turn at some walk lengths.

## 4. Conclusions

1. The laptop GPU is the fastest option: 35 to 50 times one laptop core, and 6 to 8 times the 4-core cloud machine. It needs batches of about 2,000 trials or more.
2. On the CPU, the cloud's 4 cores (17.4 trials/s) beat the laptop's 8 workers (13.9 trials/s), because each cloud core is about 1.6 times faster.
3. Ten to twenty times more candidates did not beat the original kick and walk under the original scoring. The extra search found solutions that exploit the scoring: kicks tuned to the 13 test variations, and walks with long but slow strides. The original tuning was already near the best those scores allow.
4. To get a real gain from the GPU, change what is scored, not how many candidates are tried. Score every kick on 64 or more model variations, and score the walk on speed (m/s) and sideways drift. That is about 30 minutes of GPU time.

## 5. Reproducing

From the `mujoco` folder:

```
python tools/bench.py 384 0 1,8,all                       # CPU benchmark
python tools/gpu_kick.py 384 0 --check 48                 # GPU benchmark plus a check against the CPU
python tools/gpu_search.py kick 0 -j 8                    # large GPU searches
python tools/gpu_search.py gait 0 -j 8
python tools/gpu_refine.py kick kick_right.json -j 8      # robust GPU tuning
python tools/gpu_refine.py gait walk.json -j 8
python tools/robustness.py kick_right_gpu.json 64 -j 8    # 64-variation check on the CPU
```

The GPU tools need `pip install mujoco-warp`, an NVIDIA GPU and a CUDA 12.4 or newer driver. They run on Windows and Linux. The raw outputs are in `mujoco/results/`.

### On a cloud GPU (Colab or Kaggle)

[![Open in Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/Oselazab/Humanoid-Kicker-Sim/blob/main/notebooks/gpu_tuning.ipynb)
[![Open in Kaggle](https://kaggle.com/static/images/open-in-kaggle.svg)](https://kaggle.com/kernels/welcome?src=https://github.com/Oselazab/Humanoid-Kicker-Sim/blob/main/notebooks/gpu_tuning.ipynb)

`notebooks/gpu_tuning.ipynb` runs the same tools there. Its default run is the stricter scoring
suggested in section 4: every kick tested on 64 model variations (`--variants 64`, seeds
5000 to 5063, so the 64-variation check in `robustness.py` stays unseen), or the walk scored on
speed and drift (`--objective speed`). The free T4 GPUs on Colab and Kaggle are in the same
class as the laptop's RTX 4050; Colab's paid L4 and A100 should be faster. No runs there yet.
