"""Offline checks and optional clean-room staging of the Jetson source tree."""
from __future__ import annotations

import argparse
import ast
import hashlib
import json
from pathlib import Path, PurePosixPath
import shutil
import xml.etree.ElementTree as ET

import yaml

ROOT = Path(__file__).resolve().parents[1]
CLI = ROOT / 'cli'
TOOLS = ROOT / 'tools'


def check(test, message):
    if not test:
        raise ValueError(message)


def safe_relative(name):
    p = PurePosixPath(name)
    check(p.parts and not p.is_absolute() and '..' not in p.parts
          and '\\' not in name and ':' not in name and p.as_posix() == name,
          f'Unsafe path: {name!r}')
    return Path(*p.parts)


def regular(base, name):
    f = base / safe_relative(name)
    check(f.is_file() and f.resolve() == f, f'Missing or redirected file: {f}')
    return f


def parse(path):
    return json.loads(path.read_text(encoding='utf-8'))


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def verify():
    manifest = parse(TOOLS / 'jetson_layout.json')
    for local, target in manifest.items():
        regular(ROOT, local)
        safe_relative(target)
    cli_files = {}
    for line in (CLI / 'SHA256SUMS').read_text(encoding='utf-8').splitlines():
        sha, name = line.split('  ', 1)
        check(name not in cli_files, f'Duplicate entry: {name}')
        check(digest(regular(CLI, name)) == sha, f'CLI hash mismatch: {name}')
        cli_files[name] = sha
    # Only files listed in the release manifest are staged, never caches or new files.
    for name in [*cli_files, 'SHA256SUMS']:
        manifest['cli/' + name] = 'lite3_projects_hub/launchers/lite3_cli_hub/' + name
    check(len(set(manifest.values())) == len(manifest), 'Duplicate layout targets')
    print(f'CLI: {len(cli_files)} checksums passed')
    versions = parse(CLI / 'profiles.json')
    tree = ast.parse((CLI / 'workspace.py').read_bytes())
    modes = {item.targets[0].id: ast.literal_eval(item.value) for item in tree.body
             if isinstance(item, ast.Assign) and isinstance(item.targets[0], ast.Name)
             and item.targets[0].id in ('FIXED', 'DYNAMIC')}
    check(set(modes.values()) == set(versions), 'Version list mismatch')
    for folder, key in [('continuous', 'FIXED'), ('dynamic', 'DYNAMIC')]:
        version = modes[key]
        base = ROOT / 'navigation' / folder
        files = versions[version]
        runtime = {str(p.relative_to(base).as_posix()) for p in (base / 'runtime').iterdir()
                   if p.name != '__pycache__'}
        check(runtime == {f for f in files if f.startswith('runtime/')},
              f'Unexpected runtime content: {folder}')
        for name, sha in files.items():
            f = regular(base, name)
            check(digest(f) == sha, f'Profile hash mismatch: {folder}/{name}')
            check(manifest[f.relative_to(ROOT).as_posix()] ==
                  f'lite3_nav2_20261201/candidates/{version}/{name}',
                  f'Incorrect mount target: {f}')
        print(f'{version}: {len(files)} checksums passed')
    for sub in ['cli', 'communication', 'platform', 'localization', 'mapping',
                'perception', 'navigation', 'viewer', 'tools']:
        for f in (ROOT / sub).rglob('*'):
            if f.suffix == '.py':
                compile(f.read_bytes(), str(f), 'exec')
            elif f.suffix == '.xml':
                ET.parse(f)
            elif f.suffix in ('.yaml', '.rviz'):
                yaml.safe_load(f.read_text(encoding='utf-8'))
    rviz = yaml.safe_load((ROOT / 'navigation/rviz/waypoints.rviz').read_text(encoding='utf-8'))
    displays = rviz['Visualization Manager']['Displays']
    clouds = {d['Topic']['Value'] for d in displays
              if d.get('Enabled') and d['Class'].endswith('/PointCloud2')}
    check({'/lightning/map_localization_scan', '/lite3_nav/obstacle_cloud'} <= clouds,
          'RViz cloud topics missing or disabled')
    print('Python, XML, YAML and RViz checks passed')
    return manifest


def stage(manifest, output):
    # mkdir is deliberately exclusive, including for an existing empty directory.
    output.mkdir(mode=0o700, parents=False, exist_ok=False)
    for local, target in manifest.items():
        src = regular(ROOT, local)
        dst = output / safe_relative(target)
        dst.parent.mkdir(parents=True, exist_ok=True)
        with src.open('rb') as data, dst.open('xb') as new:
            shutil.copyfileobj(data, new)
        if src.suffix == '.sh' or local == 'cli/lite3':
            dst.chmod(0o755)
        check(digest(src) == digest(dst), f'Copy mismatch: {local}')
    print(f'Staged {len(manifest)} source files in {output}. No packages installed or processes started.')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--stage', type=Path, help='Optional new staging directory, must not exist')
    args = parser.parse_args()
    files = verify()
    if args.stage is not None:
        stage(files, args.stage)
