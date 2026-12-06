"""Run many keyframe moves at once on an NVIDIA GPU with MuJoCo Warp (one move per "world").

The kick and the walk are open loop: servo commands depend only on time. The GPU
does exactly what kick.Player does (linear interpolation between keyframes, then
rate-limiting to the MG996R speed) for every world, then steps the physics. It also
keeps the numbers kick.run and gait.run_gait report.

Needs  pip install mujoco-warp  (Windows or Linux, NVIDIA GPU, CUDA 12.4+ driver).
The GPU works in 32-bit floats, so results are close to the CPU's but not identical:
confirm a winner on the CPU (kick.py / gait.py / robustness.py)."""
import os, sys, numpy as np, mujoco, warp as wp, mujoco_warp as mjw
sys.path.insert(0, os.path.dirname(__file__))
import kick

wp.config.quiet = True
MODEL = "model/kicker.xml"


@wp.kernel
def _ctrl(kt: wp.array2d(dtype=wp.float64), kv: wp.array3d(dtype=float), ids: wp.array(dtype=int),
          step: wp.array(dtype=int), dt: wp.float64, lim: float, cmd: wp.array2d(dtype=float),
          ctrl: wp.array2d(dtype=float)):
    w, j = wp.tid()
    t = wp.float64(step[0]) * dt
    K = kt.shape[1]
    tgt = kv[w, K - 1, j]
    if t < kt[w, K - 1]:
        i = int(0)
        for k in range(K - 1):
            if kt[w, k] <= t:
                i = k
        t0 = kt[w, i]
        t1 = kt[w, i + 1]
        s = float(1.0)
        if t1 > t0:
            s = float((t - t0) / (t1 - t0))
        tgt = kv[w, i, j] + s * (kv[w, i + 1, j] - kv[w, i, j])
    c = cmd[w, j] + wp.clamp(tgt - cmd[w, j], -lim, lim)
    cmd[w, j] = c
    ctrl[w, ids[j]] = c


@wp.func
def _rot(q: wp.quat):
    # rotation matrix from a MuJoCo quaternion (w, x, y, z)
    a, b, c, d = q[0], q[1], q[2], q[3]
    return wp.mat33(1.0 - 2.0 * (c * c + d * d), 2.0 * (b * c - a * d), 2.0 * (b * d + a * c),
                    2.0 * (b * c + a * d), 1.0 - 2.0 * (b * b + d * d), 2.0 * (c * d - a * b),
                    2.0 * (b * d - a * c), 2.0 * (c * d + a * b), 1.0 - 2.0 * (b * b + c * c))


@wp.kernel
def _track(step: wp.array(dtype=int), nsteps: wp.array(dtype=int), xquat: wp.array2d(dtype=wp.quat),
           xpos: wp.array2d(dtype=wp.vec3), qvel: wp.array2d(dtype=float), torso: int, ball: int, foot: int,
           vb: int, max_tilt: wp.array(dtype=float), vmax: wp.array(dtype=float), fin_R: wp.array(dtype=wp.mat33),
           fin_torso: wp.array(dtype=wp.vec3), fin_ball: wp.array(dtype=wp.vec3), fin_foot: wp.array(dtype=wp.vec3)):
    w = wp.tid()
    k = step[0] + 1                       # steps done, counting this one
    if k <= nsteps[w]:
        R = _rot(xquat[w, torso])
        max_tilt[w] = wp.max(max_tilt[w], wp.acos(wp.clamp(R[2, 2], -1.0, 1.0)))
        vmax[w] = wp.max(vmax[w], wp.length(wp.vec3(qvel[w, vb], qvel[w, vb + 1], qvel[w, vb + 2])))
        if k == nsteps[w]:
            fin_R[w] = R
            fin_torso[w] = xpos[w, torso]
            fin_ball[w] = xpos[w, ball]
            fin_foot[w] = xpos[w, foot]


@wp.kernel
def _advance(step: wp.array(dtype=int)):
    step[0] = step[0] + 1


def run_keys(key_lists, tweak=None, nconmax=48, njmax=200):
    """Simulate one keyframe list per world (all with the same number of keyframes).
    Returns a dict of numpy arrays, one entry per world."""
    m = mujoco.MjModel.from_xml_path(MODEL)
    if tweak: tweak(m)
    N, dt = len(key_lists), m.opt.timestep
    kt = np.array([[k[0] for k in ks] for ks in key_lists], np.float64)
    kv = np.array([[[k[1][j] for j in kick.JOINTS] for k in ks] for ks in key_lists], np.float32)
    nsteps = np.ceil(kt[:, -1] / dt - 1e-9).astype(np.int32)   # iterations of `while d.time < end`
    md = mjw.put_model(m)
    d = mjw.put_data(m, mujoco.MjData(m), nworld=N, nconmax=nconmax, njmax=njmax)
    kt_d, kv_d = wp.array(kt, dtype=wp.float64), wp.array(kv, dtype=float)
    ids = wp.array([m.actuator(j).id for j in kick.JOINTS], dtype=int)
    cmd = wp.array(kv[:, 0, :].copy(), dtype=float)
    step, ns = wp.zeros(1, dtype=int), wp.array(nsteps, dtype=int)
    z = lambda t=float: wp.zeros(N, dtype=t)
    max_tilt, vmax, fin_R = z(), z(), z(wp.mat33)
    fin_torso, fin_ball, fin_foot = z(wp.vec3), z(wp.vec3), z(wp.vec3)
    torso, ball, foot = m.body("torso").id, m.body("ball").id, m.body("foot_l").id
    lim = kick.SERVO_SPEED * dt

    def one():
        wp.launch(_ctrl, dim=(N, len(kick.JOINTS)), inputs=[kt_d, kv_d, ids, step, wp.float64(dt), lim, cmd, d.ctrl])
        mjw.step(md, d)
        wp.launch(_track, dim=N, inputs=[step, ns, d.xquat, d.xpos, d.qvel, torso, ball, foot, m.nv - 6,
                                         max_tilt, vmax, fin_R, fin_torso, fin_ball, fin_foot])
        wp.launch(_advance, dim=1, inputs=[step])

    one(); wp.synchronize()              # first step compiles the kernels
    with wp.ScopedCapture() as cap:      # then replay one step as a CUDA graph
        one()
    for _ in range(int(nsteps.max()) - 1):
        wp.capture_launch(cap.graph)
    wp.synchronize()
    return dict(R=fin_R.numpy(), torso=fin_torso.numpy(), ball=fin_ball.numpy(), foot=fin_foot.numpy(),
                max_tilt=np.degrees(max_tilt.numpy()), vmax=vmax.numpy(), ball0=m.body_pos[ball].copy(),
                end=kt[:, -1])


def kick_results(params, tweak=None):
    """kick.run for many parameter sets. Returns a list of result dicts (no frames)."""
    o = run_keys([kick.default_kick(p) for p in params], tweak)
    R, b, f = o["R"], o["ball"], o["foot"]
    dx, dy = b[:, 0] - o["ball0"][0], b[:, 1] - o["ball0"][1]
    return [dict(yaw_deg=np.degrees(np.arctan2(R[w, 1, 0], R[w, 0, 0])), ball_dist=float(np.hypot(dx[w], dy[w])),
                 ball_heading_deg=np.degrees(np.arctan2(dy[w], dx[w])),
                 feet_slip=float(np.linalg.norm(f[w, :2] - [0, 0.051])), ball_speed=float(o["vmax"][w]),
                 max_tilt_deg=float(o["max_tilt"][w]),
                 final_tilt_deg=np.degrees(np.arccos(np.clip(R[w, 2, 2], -1, 1))))
            for w in range(len(params))]


def gait_results(params, steps=8):
    """gait.run_gait for many parameter sets (same steps for all)."""
    import gait
    keys = []
    for p in params:
        ks, end = gait.gait_keys(p, steps, start=kick.pose())
        keys.append(ks + [(end + 0.8, ks[-1][1])])
    o = run_keys(keys, tweak=gait.far_ball)
    R, t = o["R"], o["torso"]
    return [dict(dx=float(t[w, 0]), dy=float(t[w, 1]), yaw=np.degrees(np.arctan2(R[w, 1, 0], R[w, 0, 0])),
                 tilt=np.degrees(np.arccos(np.clip(R[w, 2, 2], -1, 1))), max_tilt=float(o["max_tilt"][w]),
                 time=float(o["end"][w]))
            for w in range(len(params))]
