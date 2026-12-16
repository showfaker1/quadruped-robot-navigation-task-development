#!/usr/bin/env python3
"""Derive one live run config; path and calibration must be verified."""
import os
from pathlib import Path
import yaml

source = Path('/test-template/wlr722-offline.yaml')
target = Path('/run-data/lightning-live.yaml')
if target.exists():
    raise FileExistsError(target)
value = yaml.safe_load(source.read_text())
value['system']['map_path'] = './data/' + os.environ['WLR_MAP_NAME']
target.write_text(yaml.safe_dump(value, allow_unicode=True, sort_keys=False))
print('Created live config', target)
