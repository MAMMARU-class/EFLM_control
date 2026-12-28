"""Plot one steady multibody cycle from the exported reference trajectory."""
import argparse
from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parent


def load_leg(directory, side, contact, n):
    prefix = side.capitalize() + 'Leg/'
    keys = ('Joint/position', 'Motor/torque', 'GroundReactionForce/Fx',
            'GroundReactionForce/Fz', 'Spring/displacement', 'Spring/force')
    result = {key: np.full((n, 3 if key == 'Joint/position' else
                            2 if key == 'Motor/torque' else 1), np.nan)
              for key in keys}
    covered = np.zeros(n, dtype=bool)
    for phase, expected in (('stance', True), ('swing', False)):
        with np.load(directory / f'{side}_{phase}.npz', allow_pickle=False) as data:
            idx = data['Timing/sample_index']
            if np.any(contact[idx] != expected) or np.any(covered[idx]):
                raise ValueError(f'{side} {phase}: invalid sample indices')
            covered[idx] = True
            for key in keys:
                result[key][idx] = np.asarray(data[prefix + key]).reshape(len(idx), -1)
    if not covered.all():
        raise ValueError(f'{side}: missing samples')
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=ROOT / 'SLIP_base_traj' / 'steady_cycle.png')
    parser.add_argument('--show', action='store_true')
    args = parser.parse_args()
    directory = ROOT / 'SLIP_base_traj' / 'steady'
    with np.load(directory / 'common.npz', allow_pickle=False) as common:
        time = common['Timing/time']
        contact = common['Timing/contact_schedule']
        period = float(common['Metadata/cycle_duration'])
    legs = {side: load_leg(directory, side, contact[:, i], len(time))
            for i, side in enumerate(('left', 'right'))}
    fig, axes = plt.subplots(4, 1, figsize=(11, 11), sharex=True, constrained_layout=True)
    colors = {'left': 'tab:blue', 'right': 'tab:orange'}
    for side, data in legs.items():
        color = colors[side]
        for j, label in enumerate(('Hip', 'Knee', 'Ankle')):
            axes[0].plot(time, np.rad2deg(data['Joint/position'][:, j]),
                         color=color, linestyle=('-', '--', ':')[j], label=f'{side} {label}')
        for j, label in enumerate(('Hip', 'Knee')):
            axes[1].plot(time, data['Motor/torque'][:, j], color=color,
                         linestyle=('-', '--')[j], label=f'{side} {label}')
        for key, style, label in (('GroundReactionForce/Fx', '--', 'Fx'),
                                  ('GroundReactionForce/Fz', '-', 'Fz')):
            axes[2].plot(time, data[key][:, 0], color=color, linestyle=style,
                         label=f'{side} {label}')
        axes[3].plot(time, 1000 * data['Spring/displacement'][:, 0],
                     color=color, label=side)
    labels = ('Joint angle [deg]', 'Motor torque [Nm]',
              'Ground reaction force [N]', 'Physical spring extension [mm]')
    for ax, label in zip(axes, labels):
        ax.set_ylabel(label)
        ax.grid(alpha=.3)
        ax.legend(ncol=3, fontsize=8, loc='best')
    axes[-1].set_xlim(0, period)
    axes[-1].set_xlabel('Steady cycle time [s]')
    fig.suptitle('EFLM multibody steady cycle')
    args.output.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(args.output, dpi=160)
    if args.show:
        plt.show()
    plt.close(fig)
    print(args.output)


if __name__ == '__main__':
    main()
