#!/usr/bin/env python3
"""데스크탑에서 Supertonic 3 한국어 WAV와 문장 목록을 만든다."""

import argparse
import hashlib
import json
import sys
import time
import wave
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ts_voice.catalog import FALLBACK, normalize, phrases, read_bt_speech, spoken_text  # noqa: E402


def create_tts(model_dir):
    import sherpa_onnx

    model = Path(model_dir)
    names = ('duration_predictor.int8.onnx', 'text_encoder.int8.onnx',
             'vector_estimator.int8.onnx', 'vocoder.int8.onnx', 'tts.json',
             'unicode_indexer.bin', 'voice.bin')
    missing = [name for name in names if not (model / name).is_file()]
    if missing:
        raise FileNotFoundError(f'모델 파일이 없습니다: {missing}')
    cfg = sherpa_onnx.OfflineTtsConfig(
        model=sherpa_onnx.OfflineTtsModelConfig(
            supertonic=sherpa_onnx.OfflineTtsSupertonicModelConfig(
                duration_predictor=str(model / names[0]),
                text_encoder=str(model / names[1]),
                vector_estimator=str(model / names[2]),
                vocoder=str(model / names[3]),
                tts_json=str(model / names[4]),
                unicode_indexer=str(model / names[5]),
                voice_style=str(model / names[6]),
            ),
            num_threads=2,
            provider='cpu',
        )
    )
    if not cfg.validate():
        raise ValueError('Supertonic 모델 설정을 확인하세요')
    return sherpa_onnx.OfflineTts(cfg)


def save_pcm16(path, audio):
    from array import array

    samples = array('h', (round(max(-1.0, min(1.0, float(value))) * 32767)
                          for value in audio.samples))
    with wave.open(str(path), 'wb') as wav:
        wav.setnchannels(1)
        wav.setsampwidth(2)
        wav.setframerate(audio.sample_rate)
        wav.writeframes(samples.tobytes())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--model-dir', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--bt-config', type=Path, help='PR #45의 scenarios/table_setting/config.yaml')
    parser.add_argument('--sid', type=int, default=0, help='Supertonic 목소리 0~9')
    parser.add_argument('--num-steps', type=int, default=8, choices=(2, 8))
    parser.add_argument('--dry-run', action='store_true', help='문장 목록만 확인')
    args = parser.parse_args()
    if not 0 <= args.sid <= 9:
        parser.error('--sid는 0~9여야 합니다')
    speech = read_bt_speech(args.bt_config) if args.bt_config else None
    texts = phrases(speech)
    keys = [normalize(text) for text in texts]
    if len(set(keys)) != len(keys):
        raise ValueError('정규화 뒤 같은 키로 충돌하는 문장이 있습니다')
    if args.dry_run:
        print('\n'.join(texts))
        print(f'총 {len(texts)}문장')
        return
    if args.model_dir is None:
        parser.error('실제 생성에는 --model-dir가 필요합니다')
    import sherpa_onnx

    tts = create_tts(args.model_dir)
    cfg = sherpa_onnx.GenerationConfig()
    cfg.sid = args.sid
    cfg.num_steps = args.num_steps
    cfg.speed = 1.0
    cfg.extra['lang'] = 'ko'
    args.output.mkdir(parents=True, exist_ok=True)
    mapping = {}
    for text, key in zip(texts, keys):
        name = hashlib.sha256(key.encode('utf-8')).hexdigest()[:20] + '.wav'
        target = args.output / name
        start = time.monotonic()
        audio = tts.generate(spoken_text(text), cfg)
        if len(audio.samples) == 0:
            raise RuntimeError(f'음성 합성 결과가 비었습니다: {text}')
        save_pcm16(target, audio)
        mapping[key] = name
        print(f'{time.monotonic() - start:.2f}s {name} {text}', flush=True)
    manifest = {'schema': 1, 'engine': 'sherpa-onnx Supertonic 3 ko',
                'pronunciation': 'Korean numerals: 일 번/이 번/삼 번, 한 명/두 명',
                'num_steps': args.num_steps, 'sid': args.sid,
                'fallback': mapping[normalize(FALLBACK)], 'phrases': mapping}
    (args.output / 'manifest.json').write_text(
        json.dumps(manifest, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
    print(f'{len(mapping)}문장 저장: {args.output}')


if __name__ == '__main__':
    main()
