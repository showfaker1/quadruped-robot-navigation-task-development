"""Offline checks and optional clean-room staging of the Jetson source tree."""
from __future__ import annotations

import argparse
import ast
import hashlib
import json
import ntpath
from pathlib import Path, PurePosixPath, PureWindowsPath
import shutil
import xml.etree.ElementTree as ET

import yaml

ROOT = Path(__file__).resolve().parents[1]
CLI = ROOT / 'cli'
TOOLS = ROOT / 'tools'
NAV_VERSIONS = 'lite3_nav2_20261201/candidates'
CLI_HOME = 'lite3_projects_hub/launchers/lite3_cli_hub'


def check(test, message):
    if not test:
        raise ValueError(message)


def safe_relative(name):
    p = PurePosixPath(name)
    check(p.parts and not p.is_absolute() and '..' not in p.parts
          and '\\' not in name and ':' not in name and p.as_posix() == name,
          f'Unsafe path: {name!r}')
    for part in p.parts:
        reserved = (ntpath.isreserved(part) if hasattr(ntpath, 'isreserved')
                    else PureWindowsPath(part).is_reserved())
        check(not reserved and not part.endswith((' ', '.')),
              f'Unsafe path: {name!r}')
    return Path(*p.parts)


def regular(base, name):
    f = base / safe_relative(name)
    check(f.is_file() and f.resolve() == f, f'Missing or redirected file: {f}')
    return f


def parse(path):
    def unique(pairs):
        obj = dict(pairs)
        check(len(obj) == len(pairs), f'Duplicate keys in {path}')
        return obj
    return json.loads(path.read_text(encoding='utf-8'), object_pairs_hook=unique)


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def profile_sources(versions):
    """Resolve each pinned output independently. Never fall back on a missing override."""
    tree = ast.parse(regular(CLI, 'workspace.py').read_bytes())
    modes = {item.targets[0].id: ast.literal_eval(item.value) for item in tree.body
             if isinstance(item, ast.Assign) and isinstance(item.targets[0], ast.Name)
             and item.targets[0].id in ('FIXED', 'DYNAMIC')}
    check(len(versions) == 2 and set(modes.values()) == set(versions), 'Version list mismatch')
    fixed = versions[modes['FIXED']]
    dynamic = versions[modes['DYNAMIC']]
    extras = {'runtime/ground_filter.py', 'dynamic.launch.py'}
    check(len(fixed) == 15 and len(dynamic) == 17 and set(dynamic) == set(fixed) | extras,
          'Expected the 15-file continuous and 17-file dynamic profiles')
    for key, folder in [('FIXED', 'continuous'), ('DYNAMIC', 'dynamic')]:
        version = modes[key]
        check(len(safe_relative(version).parts) == 1, f'Invalid version: {version}')
        base = ROOT / 'navigation' / folder
        files = versions[version]
        shared = {name for name, sha in files.items()
                  if key == 'DYNAMIC' and name in fixed and sha == fixed[name]}
        # Reject stray overrides, including local copies of files shared with the base.
        expected = set(files) - shared
        actual = set()
        for parent in (base, base / 'runtime'):
            check(parent.is_dir() and parent.resolve() == parent, f'Invalid directory: {parent}')
            for child in parent.iterdir():
                check(child.resolve() == child, f'Redirected profile entry: {child}')
                if parent == base and child.name in ('runtime', 'tests') and child.is_dir():
                    continue
                if child.name == '__pycache__' and child.is_dir():
                    continue
                actual.add(child.relative_to(base).as_posix())
        check(actual == expected, f'Unexpected or missing {folder} files: {sorted(actual ^ expected)}')
        for name, sha in files.items():
            rel = safe_relative(name)
            check(isinstance(sha, str) and len(sha) == 64, f'Invalid SHA-256: {name}')
            check((len(rel.parts) == 2 and rel.parts[0] == 'runtime')
                  or (key == 'DYNAMIC' and name == 'dynamic.launch.py'),
                  f'Invalid profile path: {name}')
            source = 'continuous' if name in shared else folder
            yield f'navigation/{source}/{name}', f'{NAV_VERSIONS}/{version}/{name}', sha
        print(f'{version}: {len(files)} checksums passed ({len(shared)} shared)')


def verify():
    # Key by the destination: both runtime directories receive ordinary files,
    # even when a pair of identical files has only one source in Git.
    manifest = {}

    def add(local, target, expected=None):
        safe_relative(target)
        check(target not in manifest, f'Duplicate layout target: {target}')
        actual = digest(regular(ROOT, local))
        check(expected is None or actual == expected, f'Hash mismatch: {local}')
        manifest[target] = (local, actual)

    cli_sums = regular(CLI, 'SHA256SUMS')
    for line in cli_sums.read_text(encoding='utf-8').splitlines():
        sha, name = line.split('  ', 1)
        add('cli/' + name, CLI_HOME + '/' + name, sha)
    for name in ('workspace.py', 'profiles.json'):
        check(CLI_HOME + '/' + name in manifest, f'Unpinned CLI file: {name}')
    print(f'CLI: {len(manifest)} checksums passed')
    add('cli/SHA256SUMS', CLI_HOME + '/SHA256SUMS')
    versions = parse(regular(CLI, 'profiles.json'))
    for local, target, sha in profile_sources(versions):
        add(local, target, sha)
    reserved = tuple(f'{NAV_VERSIONS}/{v}/' for v in versions) + (CLI_HOME + '/',)
    for local, target in parse(regular(TOOLS, 'jetson_layout.json')).items():
        check(not target.startswith(reserved), f'Cannot extend a pinned directory: {target}')
        add(local, target)
    for sub in ['cli', 'communication', 'platform', 'localization', 'mapping',
                'perception', 'navigation', 'viewer', 'tools']:
        for f in (ROOT / sub).rglob('*'):
            check(not f.is_symlink(), f'Source symlink not allowed: {f}')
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
    output = output.absolute()
    check('..' not in output.parts and output.parent.resolve(strict=True) == output.parent,
          f'Invalid staging directory: {output}')
    output.mkdir(mode=0o700, parents=False, exist_ok=False)
    for target, (local, sha) in manifest.items():
        src = regular(ROOT, local)
        dst = output / safe_relative(target)
        dst.parent.mkdir(parents=True, exist_ok=True)
        check(dst.parent.resolve() == dst.parent, f'Redirected target: {dst}')
        with src.open('rb') as data, dst.open('xb') as new:
            shutil.copyfileobj(data, new)
        if src.suffix == '.sh' or local == 'cli/lite3':
            dst.chmod(0o755)
        check(digest(dst) == sha, f'Copy mismatch: {target}')
    print(f'Staged {len(manifest)} source files in {output}. No packages installed or processes started.')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--stage', type=Path, help='Optional new staging directory, must not exist')
    args = parser.parse_args()
    files = verify()
    if args.stage is not None:
        stage(files, args.stage)
