"""Package the exported numerical reference for transfer to other controllers."""
from pathlib import Path
import shutil
import json

ROOT = Path(__file__).resolve().parent


def package():
    directory = ROOT/'SLIP_base_traj'
    manifest = {
        'format_version': 2,
        'sample_period_s': 0.002,
        'coordinate_order': ['x', 'z'],
        'leg_order': ['left', 'right'],
        'segments': ['startup', 'steady'],
        'phases': ['stance', 'swing'],
        'array_format': 'NumPy compressed NPZ, allow_pickle=False',
        'steady_repeat': 'Add k*Metadata/stride_length to world x positions on cycle k',
    }
    (directory/'manifest.json').write_text(json.dumps(manifest, indent=2)+'\n')
    shutil.copyfile(ROOT.parent.parent/'_docs/EFLM_reference_trajectory_design.md',
                    directory/'FORMAT.md')
    shutil.make_archive(str(directory), 'zip', root_dir=ROOT, base_dir=directory.name)


if __name__ == '__main__':
    package()
