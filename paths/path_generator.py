"""Generate the local planner's MATLAB-compatible path library using path_generator.yaml.

Run with --output-dir to select the destination, or --plot to view the paths.
The four output files use the grid dimensions and IDs expected by localPlanner.cpp.
"""

import argparse
from importlib.util import find_spec
import math
from pathlib import Path
import sys
from tempfile import TemporaryDirectory

# Ubuntu's prebuilt SciPy extensions need the NumPy ABI they were packaged for.
# Prefer that pair when this CLI is using system Python and system SciPy.
if __name__ == '__main__' and sys.prefix == '/usr':
    system_packages = Path('/usr/lib/python3/dist-packages')
    scipy_spec = find_spec('scipy')
    if (scipy_spec and Path(scipy_spec.origin).parent.parent == system_packages
            and (system_packages / 'numpy').is_dir()):
        sys.path.insert(0, str(system_packages))

import numpy as np
import yaml
from scipy.interpolate import CubicSpline
from scipy.spatial import cKDTree


def polar_xy(radius, angle_degrees):
    angle = np.deg2rad(angle_degrees)
    return np.column_stack((radius * np.cos(angle), radius * np.sin(angle)))


def generate_paths(*, angle_step_deg, branch_angle_scale, branches_per_stage,
                   branch_radii_m, sample_spacing_m, end_knot_spacing_m):
    if type(branches_per_stage) is not int or branches_per_stage < 1:
        raise ValueError('branches_per_stage must be a positive integer')
    first_m, second_m, end_m = branch_radii_m
    if not all(math.isfinite(v) for v in (*branch_radii_m, angle_step_deg, branch_angle_scale,
                                          sample_spacing_m, end_knot_spacing_m)):
        raise ValueError('trajectory settings must be finite')
    if not (0 < first_m < second_m < end_m - end_knot_spacing_m < end_m):
        raise ValueError('branch radii must increase and leave room for the final spline knot')
    if sample_spacing_m <= 0 or angle_step_deg <= 0 or branch_angle_scale < 0:
        raise ValueError('sample spacing and angle step must be positive; angle scale must be nonnegative')
    offsets = (np.arange(branches_per_stage) - (branches_per_stage - 1) / 2) * angle_step_deg
    start_radius = np.linspace(0.0, first_m, math.ceil(first_m / sample_spacing_m) + 1)
    radius = np.linspace(0.0, end_m, math.ceil(end_m / sample_spacing_m) + 1)
    knots = np.r_[start_radius, second_m, end_m - end_knot_spacing_m, end_m]
    starts, paths, groups = [], [], []
    for group_id, first in enumerate(offsets):
        start_angle = np.linspace(0.0, first, len(start_radius))
        starts.append(polar_xy(start_radius, start_angle))
        for second in first + branch_angle_scale * offsets:
            for third in second + branch_angle_scale**2 * offsets:
                # Both MATLAB spline and CubicSpline use not-a-knot end conditions.
                spline = CubicSpline(knots, np.r_[start_angle, second, third, third])
                paths.append(polar_xy(radius, spline(radius)))
                groups.append(group_id)
    return np.array(starts), np.array(paths), np.array(groups)


def write_ply(filename, xy, group_ids, path_ids=None, endpoints=False):
    coordinates = ('end_x', 'end_y', 'end_z') if endpoints else ('x', 'y', 'z')
    columns = [xy, np.zeros(len(xy))]
    with filename.open('w', encoding='ascii') as out:
        out.write(f'ply\nformat ascii 1.0\nelement vertex {len(xy)}\n')
        for name in coordinates:
            out.write(f'property float {name}\n')
        if path_ids is not None:
            columns.append(path_ids)
            out.write('property int path_id\n')
        columns.append(group_ids)
        out.write('property int group_id\nend_header\n')
        fmt = '%.6f %.6f %.6f %d' if path_ids is None else '%.6f %.6f %.6f %d %d'
        np.savetxt(out, np.column_stack(columns), fmt=fmt)


def write_correspondences(filename, paths, *, voxel_size_m, search_radius_m,
                          offset_x_m, offset_y_m, cells_x, cells_y):
    if not all(type(n) is int and n > 0 for n in (cells_x, cells_y)):
        raise ValueError('cells_x and cells_y must be positive integers')
    if not all(math.isfinite(v) and v > 0 for v in (voxel_size_m, search_radius_m, offset_x_m, offset_y_m)):
        raise ValueError('collision grid lengths must be positive and finite')
    x = offset_x_m - voxel_size_m * np.arange(cells_x)
    scale_y = x / offset_x_m + search_radius_m / offset_y_m * (offset_x_m - x) / offset_x_m
    y = scale_y[:, None] * (offset_y_m - voxel_size_m * np.arange(cells_y))
    voxels = np.column_stack((np.repeat(x, y.shape[1]), y.ravel()))

    # One nearest sample per path is enough to decide radius membership.
    # Use full-precision samples, before the PLY writer rounds them.
    hits = np.zeros((len(voxels), len(paths)), dtype=bool)
    for path_id, path in enumerate(paths):
        distances, _ = cKDTree(path).query(voxels, distance_upper_bound=np.nextafter(search_radius_m, np.inf))
        hits[:, path_id] = distances <= search_radius_m
    with filename.open('w', encoding='ascii') as out:
        for voxel_id, row in enumerate(hits):
            ids = np.flatnonzero(row)
            print(voxel_id, *ids, -1, file=out)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, default=Path(__file__).resolve().with_suffix('.yaml'),
                        help='settings file (default: path_generator.yaml beside this script)')
    parser.add_argument('--output-dir', type=Path, default=Path.cwd(),
                        help='destination for the four planner files (default: current directory)')
    parser.add_argument('--plot', action='store_true', help='display generated trajectories with Matplotlib')
    args = parser.parse_args()
    try:
        config = yaml.safe_load(args.config.read_text(encoding='utf-8'))
        starts, paths, groups = generate_paths(**config['trajectory'])
        grid = config['collision_grid']
    except (OSError, yaml.YAMLError, KeyError, TypeError, ValueError) as error:
        parser.error(f'{args.config}: {error}')
    path_ids = np.arange(len(paths))
    args.output_dir.mkdir(parents=True, exist_ok=True)
    # Finish generating all files before replacing any existing output.
    with TemporaryDirectory(dir=args.output_dir) as temporary:
        staging = Path(temporary)
        write_ply(staging / 'startPaths.ply', starts.reshape(-1, 2),
                  np.repeat(np.arange(len(starts)), starts.shape[1]))
        write_ply(staging / 'paths.ply', paths.reshape(-1, 2),
                  np.repeat(groups, paths.shape[1]), np.repeat(path_ids, paths.shape[1]))
        write_ply(staging / 'pathList.ply', paths[:, -1], groups, path_ids, endpoints=True)
        try:
            write_correspondences(staging / 'correspondences.txt', paths, **grid)
        except (TypeError, ValueError) as error:
            parser.error(f'{args.config}: {error}')
        for output in staging.iterdir():
            output.replace(args.output_dir / output.name)
    print(f'Wrote {len(paths)} paths in {len(starts)} groups to {args.output_dir}')
    if args.plot:
        import matplotlib.pyplot as plt
        _, ax = plt.subplots()
        ax.plot(paths[:, :, 0].T, paths[:, :, 1].T, linewidth=0.6)
        ax.set(xlabel='X (m)', ylabel='Y (m)', aspect='equal')
        plt.show()


if __name__ == '__main__':
    main()
