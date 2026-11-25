#!/usr/bin/env python3
"""원본을 보존하면서 음성 파일 크기를 맞춘다. 재생하지 않는다."""
import argparse
from array import array
import audioop
import json
import math
from pathlib import Path
import wave


def amplify(raw, target=10500):
    source = array('h')
    source.frombytes(raw)
    rms = audioop.rms(raw, 2)
    gain = min(12.0, max(1.0, target / rms)) if rms else 1.0
    output = raw
    for _ in range(8):
        result = array('h')
        for sample in source:
            value = sample * gain
            magnitude = abs(value)
            if magnitude > 24000:
                magnitude = 24000 + 7000 * math.tanh((magnitude - 24000) / 7000)
            result.append(round(math.copysign(magnitude, value)))
        output = result.tobytes()
        actual = audioop.rms(output, 2)
        if not actual or abs(actual - target) <= target * .01 or gain >= 12:
            break
        gain = min(12.0, max(1.0, gain * target / actual))
    return output, gain


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--input', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if args.input.resolve() == args.output.resolve():
        parser.error('원본 보존을 위해 다른 출력 폴더를 지정하세요')
    args.output.mkdir(parents=True, exist_ok=False)
    manifest = json.loads((args.input / 'manifest.json').read_text())
    report = []
    for name in sorted(set(manifest['phrases'].values()) | {manifest['fallback']}):
        with wave.open(str(args.input / name)) as wav:
            params = wav.getparams()
            raw = wav.readframes(wav.getnframes())
        if params.sampwidth != 2:
            raise ValueError('PCM16 파일이어야 합니다')
        data, gain = amplify(raw)
        with wave.open(str(args.output / name), 'wb') as wav:
            wav.setparams(params)
            wav.writeframes(data)
        report.append(dict(file=name, gain=round(gain, 3), rms=audioop.rms(data, 2)))
    manifest['volume'] = dict(target_rms=10500, max_gain=12, soft_limit=31000)
    (args.output / 'manifest.json').write_text(json.dumps(manifest, ensure_ascii=False, indent=2)+'\n')
    (args.output / 'volume_report.json').write_text(json.dumps(report, indent=2)+'\n')
    print(f'{len(report)}개 음량 조정 완료. 재생하지 않음.')


if __name__ == '__main__':
    main()
