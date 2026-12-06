"""Kick trials on an NVIDIA GPU with MuJoCo Warp: many kicks simulated at once, one per "world".

The kick is open loop (servo commands depend only on time), so the rate-limited command
trajectory of every trial is computed up front on the CPU, then the GPU steps all worlds
together. Scores use the same formula as search_kick.score.

Needs:  pip install mujoco-warp   (Windows or Linux, NVIDIA GPU, CUDA 12.4+ driver)
usage (from the mujoco folder):
    python tools/gpu_kick.py [N trials, default 384] [seed, default 0] [--check K]
--check K also runs the first K trials on the CPU (kick.run) and compares the results."""
import sys, os, time, numpy as np, mujoco, warp as wp, mujoco_warp as mjw
sys.path.insert(0, os.path.dirname(__file__))
import kick, search_kick

MODEL = "model/kicker.xml"


def command_trajectories(m, params):
    """Rate-limited servo commands, shape (N, T, nu), exactly as kick.Player produces them."""
    dt = m.opt.timestep
    keys = [kick.default_kick(p) for p in params]
    ends = np.array([k[-1][0] for k in keys])
    nsteps = np.ceil(ends / dt - 1e-9).astype(int)          # iterations of `while d.time < end`
    T, N = nsteps.max(), len(params)
    ids = [m.actuator(j).id for j in kick.JOINTS]
    kt = np.array([[k[0] for k in ks] for ks in keys])     # (N, K) key times
    kv = np.array([[[k[1][j] for j in kick.JOINTS] for k in ks] for ks in keys])  # (N, K, 10)
    K = kt.shape[1]
    cmd = kv[:, 0].copy()
    lim = kick.SERVO_SPEED * dt
    out = np.zeros((N, T, m.nu), np.float32)
    rows = np.arange(N)
    for s in range(T):
        t = s * dt
        i = np.clip((kt <= t).sum(1) - 1, 0, K - 2)
        t0, t1 = kt[rows, i], kt[rows, i + 1]
        frac = np.where(t1 > t0, (t - t0) / np.where(t1 > t0, t1 - t0, 1), 1.0)
        tgt = kv[rows, i] + frac[:, None] * (kv[rows, i + 1] - kv[rows, i])
        tgt = np.where((t >= kt[:, -1])[:, None], kv[:, -1], tgt)
        cmd += np.clip(tgt - cmd, -lim, lim)
        out[:, s, ids] = cmd
    return out, nsteps


@wp.kernel
def set_ctrl(traj: wp.array3d(dtype=float), step: wp.array(dtype=int), ctrl: wp.array2d(dtype=float)):
    w, a = wp.tid()
    s = wp.min(step[0], traj.shape[1] - 1)
    ctrl[w, a] = traj[w, s, a]


@wp.kernel
def track(step: wp.array(dtype=int), nsteps: wp.array(dtype=int), xquat: wp.array2d(dtype=wp.quat),
          xpos: wp.array2d(dtype=wp.vec3), qvel: wp.array2d(dtype=float), torso: int, ball: int, foot: int, vb: int,
          max_tilt: wp.array(dtype=float), vmax: wp.array(dtype=float), fin_R: wp.array(dtype=wp.mat33),
          fin_ball: wp.array(dtype=wp.vec3), fin_foot: wp.array(dtype=wp.vec3)):
    w = wp.tid()
    k = step[0] + 1                      # steps done after this one
    if k <= nsteps[w]:
        q = xquat[w, torso]              # MuJoCo order: w, x, y, z
        R = wp.mat33(1.0 - 2.0 * (q[2] * q[2] + q[3] * q[3]), 0.0, 0.0,
                     2.0 * (q[1] * q[2] + q[0] * q[3]), 0.0, 0.0,
                     0.0, 0.0, 1.0 - 2.0 * (q[1] * q[1] + q[2] * q[2]))   # the 3 entries used
        max_tilt[w] = wp.max(max_tilt[w], wp.acos(wp.clamp(R[2, 2], -1.0, 1.0)))
        v = wp.vec3(qvel[w, vb], qvel[w, vb + 1], qvel[w, vb + 2])
        vmax[w] = wp.max(vmax[w], wp.length(v))
        if k == nsteps[w]:
            fin_R[w] = R
            fin_ball[w] = xpos[w, ball]
            fin_foot[w] = xpos[w, foot]


@wp.kernel
def advance(step: wp.array(dtype=int)):
    step[0] = step[0] + 1


def run_batch(params, nconmax=48, njmax=200):
    m = mujoco.MjModel.from_xml_path(MODEL)
    traj, nsteps = command_trajectories(m, params)
    N, T = len(params), traj.shape[1]
    md = mjw.put_model(m)
    d = mjw.put_data(m, mujoco.MjData(m), nworld=N, nconmax=nconmax, njmax=njmax)
    g = lambda a, dt=float: wp.array(a, dtype=dt)
    traj_d, ns_d, step = wp.array(traj, dtype=float), g(nsteps, int), wp.zeros(1, dtype=int)
    max_tilt, vmax = wp.zeros(N, dtype=float), wp.zeros(N, dtype=float)
    fin_R, fin_ball, fin_foot = wp.zeros(N, dtype=wp.mat33), wp.zeros(N, dtype=wp.vec3), wp.zeros(N, dtype=wp.vec3)
    torso, ball, foot = m.body("torso").id, m.body("ball").id, m.body("foot_l").id
    vb = m.nv - 6

    def one_step():
        wp.launch(set_ctrl, dim=(N, m.nu), inputs=[traj_d, step, d.ctrl])
        mjw.step(md, d)
        wp.launch(track, dim=N, inputs=[step, ns_d, d.xquat, d.xpos, d.qvel, torso, ball, foot, vb,
                                        max_tilt, vmax, fin_R, fin_ball, fin_foot])
        wp.launch(advance, dim=1, inputs=[step])

    one_step()                       # compile kernels before capture
    wp.synchronize()
    with wp.ScopedCapture() as cap:
        one_step()
    for _ in range(T - 1):           # T steps in total
        wp.capture_launch(cap.graph)
    wp.synchronize()

    R, bp, fp = fin_R.numpy(), fin_ball.numpy(), fin_foot.numpy()
    b0 = m.body_pos[ball]
    dx, dy = bp[:, 0] - b0[0], bp[:, 1] - b0[1]
    res = []
    for w in range(N):
        r = dict(yaw_deg=np.degrees(np.arctan2(R[w, 1, 0], R[w, 0, 0])), ball_dist=np.hypot(dx[w], dy[w]),
                 ball_heading_deg=np.degrees(np.arctan2(dy[w], dx[w])),
                 feet_slip=np.linalg.norm(fp[w, :2] - [0, 0.051]), ball_speed=float(vmax.numpy()[w]),
                 max_tilt_deg=np.degrees(max_tilt.numpy()[w]),
                 final_tilt_deg=np.degrees(np.arccos(np.clip(R[w, 2, 2], -1, 1))))
        res.append((score_from(r), r))
    return res


def score_from(r):
    """search_kick.score, from a result dict."""
    ok = (r["final_tilt_deg"] < 10 and r["max_tilt_deg"] < 25 and abs(r["yaw_deg"]) < 10 and r["feet_slip"] < 0.03)
    s = r["ball_speed"] * np.cos(np.radians(r["ball_heading_deg"])) - 0.01 * abs(r["ball_heading_deg"])
    return s if ok else -1 + 0.001 * min(r["ball_speed"], 1)


if __name__ == "__main__":
    args = sys.argv[1:]
    check, near = 0, None
    if "--near" in args:                 # sample around kick_right.json instead of uniformly
        i = args.index("--near"); near = float(args[i + 1]); del args[i:i + 2]
    if "--check" in args:
        i = args.index("--check"); check = int(args[i + 1]); del args[i:i + 2]
    n = int(args[0]) if args else 384
    seed = int(args[1]) if len(args) > 1 else 0
    wp.config.quiet = True
    wp.init()
    print("device", wp.get_device().name, "| mujoco", mujoco.__version__, "| warp", wp.__version__)
    rng = np.random.default_rng(seed)
    import json
    centre = json.load(open("kick_right.json")) if near else None
    params = [search_kick.sample(rng, centre, near) for _ in range(n)]   # near=None: same batch as tools/bench.py
    run_batch(params[:8])            # warm-up: kernel compile and graph set-up
    t0 = time.perf_counter()
    m = mujoco.MjModel.from_xml_path(MODEL); command_trajectories(m, params)
    tc = time.perf_counter() - t0
    t0 = time.perf_counter()
    res = run_batch(params)
    dt = time.perf_counter() - t0
    print(f"GPU: {n} trials in {dt:.1f} s = {n / dt:.2f} trials/s (of which {tc:.1f} s is CPU command set-up)"
          f"   upright {sum(r[0] > 0 for r in res)}/{n}")
    print("score checksum", round(float(sum(r[0] for r in res)), 6))
    if check:
        cpu = [search_kick.score(p)[0] for p in params[:check]]
        gpu = [r[0] for r in res[:check]]
        agree = sum((a > 0) == (b > 0) for a, b in zip(cpu, gpu))
        both = [(a, b) for a, b in zip(cpu, gpu) if a > 0 and b > 0]
        print(f"vs CPU on {check} trials: same upright/fell verdict {agree}/{check}; "
              f"score diff where both upright: mean {np.mean([abs(a - b) for a, b in both]) if both else 0:.3f}")
        ci, gi = np.argsort(cpu)[::-1][:10], np.argsort(gpu)[::-1][:10]
        print("top-10 overlap CPU vs GPU ranking:", len(set(ci) & set(gi)))
