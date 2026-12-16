#!/usr/bin/env bash
# Recompile one file and relink from the deployed build's read-only objects.
# Run inside the matching Jetson image with --network none and a writable output mount.
set -euo pipefail
if [[ $(ls /sys/class/net) != lo ]]; then
    echo 'The NDT candidate build requires a loopback-only container.' >&2
    exit 2
fi
if [[ $# != 3 ]]; then
    echo 'usage: build_candidate.sh SOURCE_DIR LIGHTNING_CMAKE_BUILD_DIR CANDIDATE_DIR' >&2
    exit 2
fi
set +u
source /opt/ros/humble/setup.bash
set -u
export LC_ALL=C.UTF-8
python3 - "$@" <<'PY'
from pathlib import Path
import hashlib
import json
import re
import shlex
import subprocess
import sys


src, build, output = (Path(value).resolve() for value in sys.argv[1:])
if output.is_relative_to(src) or output.is_relative_to(build) or output.exists():
    raise ValueError('select a new candidate directory outside the original source and build')
target = build / 'src/CMakeFiles/lightning.libs.dir'
relative_source = Path('src/core/localization/lidar_loc/lidar_loc.cc')
origin_source = src / relative_source
origin_object = target / 'core/localization/lidar_loc/lidar_loc.cc.o'
cache = (build / 'CMakeCache.txt').read_text(encoding='utf-8')


def cache_path(name):
    match = re.search(rf'^{name}:[^=]+=(.+)$', cache, re.MULTILINE)
    if match is None:
        raise ValueError(f'CMake cache lacks {name}')
    return match[1]


relocations = ((cache_path('CMAKE_HOME_DIRECTORY'), str(src)),
               (cache_path('CMAKE_CACHEFILE_DIR'), str(build)))


def relocate(arg):
    for before, after in relocations:
        if before != after:
            arg = arg.replace(before, after)
    return arg


def sha256(path):
    with path.open('rb') as file:
        digest = hashlib.sha256()
        for block in iter(lambda: file.read(1024 * 1024), b''):
            digest.update(block)
        return digest.hexdigest()


def substitute_flag(command, flag, value, required=True):
    indices = [i for i, arg in enumerate(command) if arg == flag]
    if not indices and not required:
        return
    if len(indices) != 1:
        raise ValueError(f'expected one {flag} in the generated command')
    command[indices[0] + 1] = str(value)


candidate = origin_source.read_text(encoding='utf-8')
include = '#include <algorithm>'
namespace = 'namespace lightning::loc {'
if candidate.count(include) != 1 or candidate.count(namespace) != 1:
    raise ValueError('unexpected lidar_loc.cc source anchors')
candidate = candidate.replace(include, include + '\n#include <cstdlib>\n#include <string_view>')
candidate = candidate.replace(namespace, namespace + r'''

namespace {
double ReplayFineNdtEpsilon() {
    static const double epsilon = [] {
        const char* configured = std::getenv("LITE3_NDT_REPLAY_EPSILON");
        const std::string_view value = configured == nullptr ? "0.1" : configured;
        if (value == "0.1") return 0.1;
        if (value == "0.05") return 0.05;
        if (value == "0.03") return 0.03;
        LOG(FATAL) << "Invalid isolated fine NDT epsilon: " << value;
        return 0.1;
    }();
    return epsilon;
}
}  // namespace
''')
for variable in ('pcl_ndt_', 'ndt'):
    statement = f'    {variable}->setStepSize(0.1);'
    if candidate.count(statement) != 1:
        raise ValueError(f'expected one fine-only {variable} NDT setup')
    suffix = f'\n    {variable}->setTransformationEpsilon(ReplayFineNdtEpsilon());'
    if variable == 'pcl_ndt_':
        suffix += '\n    LOG(INFO) << "NDT_MOTION_EPSILON=" << pcl_ndt_->getTransformationEpsilon();'
    candidate = candidate.replace(statement, statement + suffix)

flags = {}
for line in (target / 'flags.make').read_text(encoding='utf-8').splitlines():
    match = re.fullmatch(r'(CXX_[A-Z]+)\s*=\s*(.*)', line)
    if match:
        flags[match[1]] = match[2]
recipe = (target / 'build.make').read_text(encoding='utf-8').splitlines()
compile_lines = [line.strip() for line in recipe if line.startswith('\t') and ' -c ' in line
                 and 'lidar_loc.cc.o' in line and line.rstrip().endswith('/lidar_loc.cc')]
if len(compile_lines) != 1:
    raise ValueError('expected a single generated lidar_loc.cc compile recipe')
command = compile_lines[0]
for name, value in flags.items():
    command = command.replace(f'$({name})', value)
if '$(' in command:
    raise ValueError(f'unknown Make variable in compile recipe: {command}')
compile_argv = [relocate(arg) for arg in shlex.split(command)]
build_cwd = target.parent.parent
compile_cwd = build_cwd
if compile_argv[:1] == ['cd']:
    if compile_argv[2] != '&&':
        raise ValueError('unexpected generated compile command prefix')
    compile_cwd = Path(compile_argv[1])
    compile_argv = compile_argv[3:]

link_lines = (target / 'link.txt').read_text(encoding='utf-8').splitlines()
if len([line for line in link_lines if line.strip()]) != 1:
    raise ValueError('expected one generated link command')
link_argv = []
for arg in shlex.split(link_lines[0]):
    if arg.startswith('@'):
        response_file = build_cwd / relocate(arg[1:])
        link_argv.extend(shlex.split(response_file.read_text(encoding='utf-8')))
    else:
        link_argv.append(arg)
link_argv = [relocate(arg) for arg in link_argv]
object_indices = [i for i, arg in enumerate(link_argv) if arg.endswith('/lidar_loc.cc.o')]
if len(object_indices) != 1 or (build_cwd / link_argv[object_indices[0]]).resolve() != origin_object:
    raise ValueError('link command does not uniquely identify the deployed lidar_loc.cc.o')

output.mkdir(parents=True)
patched_source = output / 'lidar_loc.cc'
patched_object = output / 'lidar_loc.cc.o'
candidate_lib = output / 'liblightning.libs.so'
patched_source.write_text(candidate, encoding='utf-8')
substitute_flag(compile_argv, '-o', patched_object)
substitute_flag(compile_argv, '-MF', output / 'lidar_loc.cc.o.d', required=False)
substitute_flag(compile_argv, '-c', patched_source)
compile_argv.extend(['-iquote', str(origin_source.parent)])
link_argv[object_indices[0]] = str(patched_object)
substitute_flag(link_argv, '-o', candidate_lib)

print('NDT_ORIGINAL_COMPILE', shlex.join(compile_argv), flush=True)
subprocess.run(compile_argv, cwd=compile_cwd, check=True)
print('NDT_CANDIDATE_RELINK', candidate_lib, flush=True)
subprocess.run(link_argv, cwd=build_cwd, check=True)
with (output / 'readelf.txt').open('w', encoding='utf-8') as stream:
    subprocess.run(['readelf', '-d', str(candidate_lib)], check=True, stdout=stream)
with (output / 'ldd.txt').open('w', encoding='utf-8') as stream:
    subprocess.run(['ldd', str(candidate_lib)], check=True, stdout=stream)

provenance = {
    'source': str(origin_source), 'source_sha256': sha256(origin_source),
    'source_object': str(origin_object), 'source_object_sha256': sha256(origin_object),
    'candidate_source_sha256': sha256(patched_source),
    'candidate_library_sha256': sha256(candidate_lib),
    'compile_argv': compile_argv, 'link_argv': link_argv,
    'config_variable': 'LITE3_NDT_REPLAY_EPSILON', 'values': ['0.1', '0.05', '0.03'],
}
(output / 'provenance.json').write_text(json.dumps(provenance, indent=2) + '\n', encoding='utf-8')
print('NDT_CANDIDATE_SHA256', provenance['candidate_library_sha256'], flush=True)
PY
