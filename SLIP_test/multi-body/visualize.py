"""Matplotlib views of the stored, physically integrated motion."""
from common import ROOT, model, mj, np
from itertools import count

OUT = ROOT / 'integrated'


def read(hold):
    path = OUT / ('hold.npz' if hold else 'motion.npz')
    with np.load(path, allow_pickle=False) as source:
        return {key: source[key].copy() for key in source.files}


def play(hold=False):
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation

    data = read(hold)
    q = data['qpos']
    t = data['time']
    contact = data['ref_contact']
    m = model()
    d = mj.MjData(m)
    fig, ax = plt.subplots(figsize=(11, 5))
    ax.axhline(0, color='black', linewidth=1)
    ax.set_aspect('equal')
    ax.set_ylim(-.04, .60)
    ax.set_xlabel('Forward position [m]')
    ax.set_ylabel('Height [m]')
    body, = ax.plot([], [], 'ko', markersize=9, label='Body')
    limbs = []
    for side, color in [('left', 'tab:blue'), ('right', 'tab:orange')]:
        thigh, = ax.plot([], [], color=color, lw=3, label=side.capitalize())
        shin, = ax.plot([], [], color=color, lw=3)
        limbs.append((side, thigh, shin))
    trail, = ax.plot([], [], color='gray', alpha=.5, lw=1)
    stamp = ax.text(.02, .95, '', transform=ax.transAxes)
    ax.legend(loc='upper right')
    with np.load(ROOT/'SLIP_base_traj/steady/common.npz') as steady:
        period = len(steady['Timing/time'])
    if len(q) < period:
        raise ValueError('Generate at least one steady cycle with torque.py --cycles 1')
    # Match the forward displacement across the seam using the last sample velocity.
    stride = q[-1,0] - q[-period,0] + data['qvel'][-1,0]*(t[1]-t[0])
    history = []

    def draw(frame):
        sample = frame * 16
        loops, offset = divmod(sample - len(q), period)
        i = sample if sample < len(q) else len(q)-period+offset
        d.qpos[:] = q[i]
        d.qpos[0] += max(0, loops+1)*stride
        mj.mj_forward(m, d)
        body.set_data([d.qpos[0]], [d.qpos[1]])
        for leg, (side, thigh, shin) in enumerate(limbs):
            hip = d.body(side+'_thigh').xpos[[0, 2]]
            knee = d.body(side+'_shank').xpos[[0, 2]]
            toe = d.site(side+'_Y').xpos[[0, 2]]
            thigh.set_data([hip[0], knee[0]], [hip[1], knee[1]])
            shin.set_data([knee[0], toe[0]], [knee[1], toe[1]])
            style = '-' if contact[i, leg] else '--'
            thigh.set_linestyle(style)
            shin.set_linestyle(style)
        history.append(d.qpos[:2].copy())
        del history[:-26]
        trail.set_data(*np.asarray(history).T)
        ax.set_xlim(d.qpos[0]-.5, d.qpos[0]+.65)
        stamp.set_text(f't = {sample*(t[1]-t[0]):.2f} s')

    animation = FuncAnimation(fig, draw, frames=count, interval=1000/31.25,
                              repeat=False, cache_frame_data=False)
    def on_key(event):
        if event.key == ' ':
            if getattr(animation, 'paused', False):
                animation.resume()
                animation.paused = False
            else:
                animation.pause()
                animation.paused = True
    fig.canvas.mpl_connect('key_press_event', on_key)
    plt.show()
    plt.close(fig)


def graph(hold=False):
    import matplotlib.pyplot as plt

    data = read(hold)
    t = data['time']
    q = data['qpos']
    cmd = data['command']
    m = model()
    fig, axes = plt.subplots(3, 1, sharex=True, figsize=(12, 9), constrained_layout=True)
    for side, color, j, k in [('Left', 'tab:blue', 3, 7),
                              ('Right', 'tab:orange', 8, 12)]:
        for n, (label, style) in enumerate([('hip', '-'), ('knee', '--')]):
            axes[0].plot(t, np.rad2deg(q[:, j+n]), color=color, ls=style,
                         label=f'{side} {label}')
            axes[1].plot(t, cmd[:, (0 if side == 'Left' else 2)+n], color=color,
                         ls=style, label=f'{side} {label}')
        axes[2].plot(t, 1000*(q[:, k]-m.qpos_spring[k]), color=color, label=side)
    for ax, label in zip(axes, ('Joint angle [deg]', 'Commanded torque [Nm]',
                                 'Physical spring extension [mm]')):
        ax.set_ylabel(label)
        ax.grid(alpha=.3)
        ax.legend(ncol=4, fontsize=8)
    axes[-1].set_xlabel('Time [s]')
    path = OUT / ('hold_graph.png' if hold else 'motion_graph.png')
    fig.savefig(path, dpi=160)
    print(path)
    plt.show()
    plt.close(fig)
