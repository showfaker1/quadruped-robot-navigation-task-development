#!/usr/bin/env python3
"""Build a 5 cm map configuration from a measured lidar-to-floor distance."""
import json
import math
import os
from pathlib import Path
import yaml

source = Path('/test-template/wlr722-offline.yaml')
target = Path('/run-data/lightning-live.yaml')
metadata = Path('/run-data/projection-parameters.json')
height = float(os.environ['WLR_LIDAR_HEIGHT'])
origin = os.environ['WLR_HEIGHT_SOURCE'].strip()
minimum = float(os.environ['WLR_OBSTACLE_MIN'])
maximum = float(os.environ['WLR_OBSTACLE_MAX'])
if not all(math.isfinite(x) for x in (height, minimum, maximum)) or height <= 0 or minimum < 0 or maximum <= minimum:
    raise ValueError('invalid lidar or obstacle height bounds')
if not origin:
    raise ValueError('height source is required')
if target.exists() or metadata.exists():
    raise FileExistsError('run configuration already exists')
value = yaml.safe_load(source.read_text())
value['system']['map_path'] = './data/' + os.environ['WLR_MAP_NAME']
value['system']['with_loop_closing'] = False
value['g2p5']['grid_map_resolution'] = 0.05
value['g2p5']['esti_floor'] = False
value['g2p5']['floor_height'] = -height
value['g2p5']['min_th_floor'] = minimum
value['g2p5']['max_th_floor'] = maximum
parameters = {
    'grid_resolution_m': 0.05,
    'lidar_to_floor_m': height,
    'lidar_height_source': origin,
    'floor_height_local_m': -height,
    'height_reference': 'local LiDAR frame, assumes near-level mounting and ground',
    'obstacle_min_height_m': value['g2p5']['min_th_floor'],
    'obstacle_max_height_m': value['g2p5']['max_th_floor'],
    'obstacle_height_source': 'operator-supplied trial bounds; verify for site',
    'extrinsics_source': 'existing Lightning template initial values; uncalibrated',
}
with target.open('x') as config_file:
    yaml.safe_dump(value, config_file, allow_unicode=True, sort_keys=False)
with metadata.open('x') as metadata_file:
    json.dump(parameters, metadata_file, ensure_ascii=False, indent=2)
    metadata_file.write('\n')
print('已生成 5 cm 栅格配置；雷达离地', height, 'm；来源', origin)
print('障碍高度区间', minimum, '至', maximum, 'm；须对照现场核验。', flush=True)
