"""Grafikon a meresi CSV-kbol: palya + robot utja, es a hiba az ido fuggvenyeben."""

import argparse
import csv
import math
import os

import matplotlib
matplotlib.use('Agg')  # ablak nelkul, csak fajlba ment
import matplotlib.pyplot as plt  # noqa: E402

from path_tracking_compare.path_generator import (  # noqa: E402
    circle_points, figure8_points, track_points)

PATHS = {
    'circle': circle_points,
    'figure8': figure8_points,
    'track': track_points,
}


def read_csv(filename):
    """CSV beolvasasa oszloponkent."""
    data = {'t': [], 'x': [], 'y': [], 'error': []}
    with open(filename, newline='') as f:
        for row in csv.DictReader(f):
            for key in data:
                data[key].append(float(row[key]))
    return data


def parse_name(filename):
    """Pl. stanley_figure8_k4.csv -> ('stanley', 'figure8', 'k4')."""
    parts = os.path.basename(filename)[:-4].split('_')
    # a pure_pursuit-ban is van alahuzas
    if parts[0] == 'pure':
        parts = ['pure_pursuit'] + parts[2:]
    # ha atnevezted (pl. k4), az is kerul a feliratba, az idobelyeg nem
    tag = parts[2] if len(parts) > 2 and not parts[2].isdigit() else ''
    return parts[0], parts[1], tag


def main():
    parser = argparse.ArgumentParser(description='Meresi eredmenyek abrazolasa')
    parser.add_argument('files', nargs='+', help='CSV fajlok (azonos palyarol)')
    parser.add_argument('--size', type=float, default=8.0, help='palya merete')
    parser.add_argument('--out', default=None, help='kimeneti png')
    args = parser.parse_args()

    fig, (ax_path, ax_err) = plt.subplots(1, 2, figsize=(13, 5))

    path_type = None
    for filename in args.files:
        method, path_type, tag = parse_name(filename)
        name = f'{method} {tag}'.strip()
        data = read_csv(filename)
        errors = data['error']
        mean = sum(errors) / len(errors)
        rms = math.sqrt(sum(e * e for e in errors) / len(errors))
        print(f'{name:17s} {path_type:8s} atlag {mean:.3f} m  RMS {rms:.3f} m  '
              f'max {max(errors):.3f} m')

        label = f'{name} (RMS {rms:.3f} m)'
        ax_path.plot(data['x'], data['y'], label=label)
        ax_err.plot(data['t'], errors, label=label)

    # referencia palya
    if path_type in PATHS:
        points = PATHS[path_type](args.size, 400)
        ax_path.plot([p[0] for p in points], [p[1] for p in points],
                     'k--', linewidth=1, label='referencia pálya')

    ax_path.set_title(f'Pálya és a robot útja ({path_type})')
    ax_path.set_xlabel('x [m]')
    ax_path.set_ylabel('y [m]')
    ax_path.axis('equal')
    ax_path.grid(True)
    ax_path.legend()

    ax_err.set_title('Követési hiba')
    ax_err.set_xlabel('idő [s]')
    ax_err.set_ylabel('hiba [m]')
    ax_err.grid(True)
    ax_err.legend()

    fig.tight_layout()
    out = args.out or os.path.join(os.path.dirname(args.files[0]) or '.',
                                   f'{path_type}.png')
    fig.savefig(out, dpi=120)
    print(f'Mentve: {out}')


if __name__ == '__main__':
    main()
