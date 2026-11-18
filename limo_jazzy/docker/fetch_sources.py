#!/usr/bin/env python3
"""limo_jazzy.repos 의 저장소를 고정 커밋으로 얕게(--depth 1) 받는다.
vcs import --shallow 는 브랜치 끝이 아닌 커밋 해시를 못 받고, OrbbecSDK_ROS2 전체 기록은 약 0.9 GB 라서 따로 만들었다.
사용: python3 fetch_sources.py limo_jazzy.repos src
"""
import os
import subprocess
import sys

import yaml

repos_file, dest = sys.argv[1], sys.argv[2]
with open(repos_file) as f:
    repos = yaml.safe_load(f)['repositories']
for name, r in repos.items():
    path = os.path.join(dest, name)
    if os.path.isdir(os.path.join(path, '.git')):
        print(f'{name}: 이미 있음, 건너뜀')
        continue
    os.makedirs(path, exist_ok=True)
    run = lambda *a: subprocess.run(['git', '-C', path, *a], check=True)
    run('init', '-q')
    run('remote', 'add', 'origin', r['url'])
    run('fetch', '-q', '--depth', '1', 'origin', r['version'])
    run('checkout', '-q', 'FETCH_HEAD')
    head = subprocess.run(['git', '-C', path, 'rev-parse', 'HEAD'], capture_output=True, text=True).stdout.strip()
    print(f'{name}: {head}')
    if head != r['version']:
        sys.exit(f'{name}: 커밋이 다름 ({head} != {r["version"]})')
