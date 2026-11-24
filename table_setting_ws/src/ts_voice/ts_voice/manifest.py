"""음성 파일 일부가 손상돼도 나머지 안내를 사용할 수 있게 목록을 읽는다."""
import json
from pathlib import Path


def load_manifest(root):
    root = Path(root).resolve()
    warnings = []
    try:
        data = json.loads((root / 'manifest.json').read_text())
        if data.get('schema') != 1 or not isinstance(data.get('phrases'), dict):
            raise ValueError('manifest schema 또는 phrases 형식 오류')
    except (OSError, ValueError, AttributeError) as exc:
        return {}, None, [f'음성 목록을 읽지 못했습니다: {exc}']

    def valid(name):
        if not isinstance(name, str):
            return False
        p = (root / name).resolve()
        return p.is_relative_to(root) and p.is_file() and p.stat().st_size > 44

    phrases = {}
    for key, name in data['phrases'].items():
        if valid(name):
            phrases[key] = name
        else:
            warnings.append(f'누락/빈 음성 파일: {name}')
    fallback = root / data['fallback'] if valid(data.get('fallback')) else None
    if fallback is None:
        warnings.append('기본 안내도 없습니다. 사용할 수 없는 문장은 오류 로그에 남깁니다.')
    return phrases, fallback, warnings
