"""Command line for the JoJo A3 simulator."""
import argparse
import json
from pathlib import Path

from .model import Config, verify_assets
from .suite import check_logs, export_model, run_one, suite
from .tasks import DURATION, WAVES, Task


def main():
    parser = argparse.ArgumentParser(prog='python -m sim.a3', description='JoJo A3 · 3-DOF arms + 5-point anti-tip')
    commands = parser.add_subparsers(dest='command', required=True)
    for key, help_text in [('view', 'interactive 3D viewer'), ('run', 'headless trial; exit 1 on trial failure')]:
        sub = commands.add_parser(key, help=help_text)
        names = [n for n in DURATION if n != 'manual' or key == 'view']
        sub.add_argument('task', nargs='?', choices=names, default='grasp')
        sub.add_argument('--step-ms', type=int, choices=(1, 2), default=2)
        sub.add_argument('--mass-kg', type=float, default=Config.mass)
        sub.add_argument('--com-mm', type=float, nargs=3, metavar=('X', 'Y', 'Z'), help='relative to axle ground origin')
        sub.add_argument('--friction', type=float, default=Config.friction, help='drive wheel friction')
        sub.add_argument('--follower-mu', type=float, default=Config.follower_mu)
        sub.add_argument('--torque-nm', type=float, default=Config.torque, help='per-wheel limit')
        sub.add_argument('--payload-g', type=float, default=50., help='grasp cube mass in grams')
        sub.add_argument('--no-hold', action='store_true', help='disable active encoder position hold')
        sub.add_argument('--seed', type=int, help='goto')
        sub.add_argument('--delay-ms', type=int, help='brake')
        sub.add_argument('--push-n', type=float, help='push')
        sub.add_argument('--slope-deg', type=float, help='slope')
        sub.add_argument('--threshold-mm', type=float, help='threshold')
        if key == 'run':
            sub.add_argument('--out', type=Path, help='new directory for trace and result')
        else:
            sub.add_argument('--frames', type=int, help='close after N rendered frames')
    for key, help_text in [('suite', 'run regressions and stress probes into a new directory'),
                           ('check', 'verify a suite directory and its compressed traces'),
                           ('export', 'export portable MJCF, assets and mass budget into a new directory'),
                           ('movie', 'render grasp & room demo videos into a new directory (requires ffmpeg)')]:
        commands.add_parser(key, help=help_text).add_argument('folder', type=Path)
    args = parser.parse_args()
    try:
        if args.command == 'suite':
            result = suite(args.folder)['summary']
            print(json.dumps(result['counts'], indent=2))
            print('Nominal + time-step criteria only:', result['nominal_only'])
            return int(not result['nominal_only'])
        if args.command == 'check':
            print(check_logs(args.folder))
        elif args.command == 'export':
            print(export_model(args.folder))
        elif args.command == 'movie':
            from .movie import render
            render(args.folder)
        else:
            params = {}
            for name, key in [('goto', 'seed'), ('brake', 'delay_ms'), ('push', 'push_n'),
                              ('slope', 'slope_deg'), ('threshold', 'threshold_mm')]:
                value = getattr(args, key)
                if value is not None:
                    if args.task != name:
                        parser.error(f"--{key.replace('_', '-')} applies only to {name}")
                    params[key] = value
            task = Task(args.task, **params)
            x, y, z = [a*.001 for a in args.com_mm] if args.com_mm else (None, None, None)
            cfg = Config(dt=args.step_ms*.001, arms=args.task in WAVES, mass=args.mass_kg,
                         com_x=x, com_y=y, com_z=z, friction=args.friction,
                         follower_mu=args.follower_mu, torque=args.torque_nm,
                         hold=not args.no_hold, payload_kg=args.payload_g*.001)
            if args.command == 'run':
                result = run_one(task, cfg, args.out)
                print(json.dumps(result, indent=2, allow_nan=False))
                return int(not result['passed'])
            from .viewer import launch
            verify_assets()
            launch(task, cfg, args.frames)
    except (ValueError, OSError, RuntimeError) as error:
        parser.error(str(error))


if __name__ == '__main__':
    raise SystemExit(main())
