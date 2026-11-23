#!/usr/bin/env python3
"""ROS·스피커 없이 문장 목록과 재생 순서를 다시 확인한다."""

import sys
import json
import os
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ts_voice.audio import find_card_device  # noqa: E402
from ts_voice.catalog import DEFAULT_SPEECH, normalize, phrases, priority, compose_keys, fragments, read_bt_speech, missing_phrases  # noqa: E402
from ts_voice.queueing import SpeechQueue  # noqa: E402


class VoiceTest(unittest.TestCase):
    def test_compound_help_keeps_every_location_and_item(self):
        available = {normalize(text) for text in fragments()}
        for text in (
            '식기함에 컵이 없어 1번 테이블 1번 자리, 1번 테이블 2번 자리에 컵을 놓지 못했습니다. 컵을 직접 놓아 주세요.',
            '1번 테이블 2번 자리로 가는 길이 막혀 접시, 컵을 놓지 못했습니다. 길을 막은 물건을 치우고 직접 놓아 주세요.',
            '시간이 모자라 1번 테이블 1번 자리 컵, 2번 테이블 2번 자리 접시는 놓지 않았습니다. 직접 놓아 주세요.',
        ):
            # '가는'은 BT 길 막힘 문장에 포함된다.
            parts = compose_keys(text, available)
            self.assertIsNotNone(parts, text)
            self.assertEqual(''.join(parts), normalize(text))
        self.assertIsNone(compose_keys('원인 미상의 고장 코드 999', available))

    def test_manifest_matches_bt_config(self):
        config = os.environ.get('TS_VOICE_BT_CONFIG')
        manifest = os.environ.get('TS_VOICE_MANIFEST')
        speech = read_bt_speech(config) if config else DEFAULT_SPEECH
        available = (json.loads(Path(manifest).read_text())['phrases'] if manifest
                     else {normalize(p): 'fixture.wav' for p in phrases(speech)})
        self.assertEqual(missing_phrases(speech, available), [])
        changed = dict(speech, start='{table}번 테이블을 지금부터 세팅합니다.')
        self.assertTrue(missing_phrases(changed, available))

    def test_bt_phrases_and_normalization(self):
        catalog = phrases()
        self.assertIn('1번 테이블 2명 세팅 주문을 확인했습니다.', catalog)
        self.assertIn('3번 테이블 2번 자리에 컵을 놓지 못했습니다. 컵을 직접 놓아 주세요.', catalog)
        self.assertEqual(normalize('1번 테이블 세팅을 시작합니다.'),
                         normalize('1번   테이블 세팅을 시작합니다!'))
        self.assertNotEqual(normalize('1번 테이블 세팅을 시작합니다.'),
                            normalize('1번 테이블 두 자리 세팅을 시작합니다.'))
        self.assertEqual(len(catalog), len({normalize(text) for text in catalog}))

    def test_urgent_playback_order_and_no_drop(self):
        q = SpeechQueue(normal_limit=2)
        person = DEFAULT_SPEECH['person_near']
        help_one = '1번 테이블 1번 자리에 컵을 놓지 못했습니다.'
        help_two = '작업을 멈췄습니다. 이유: 팔 오류입니다.'
        self.assertTrue(q.put('주문 확인', 2))
        self.assertTrue(q.put('시작', 2))
        self.assertFalse(q.put('초과 일반 안내', 2))
        self.assertTrue(q.put(help_one, priority(help_one, person)))
        self.assertTrue(q.put(help_two, priority(help_two, person)))
        self.assertTrue(q.put(person, priority(person, person)))
        self.assertEqual([q.get() for _ in range(5)],
                         [person, help_one, help_two, '주문 확인', '시작'])
        q.close()

    def test_find_card_by_name_not_number(self):
        cards = (' 0 [Device         ]: USB-Audio - USB PnP Audio Device\n'
                 '                      USB PnP Audio Device at usb-3610000.usb-2.3.3, full speed\n'
                 ' 2 [APE            ]: tegra-ape - NVIDIA Jetson Orin NX APE\n'
                 '                      NVIDIA-Jetson\n'
                 ' 3 [Device_1       ]: USB-Audio - USB Audio Device\n'
                 '                      GeneralPlus USB Audio Device at usb-3610000.usb-2.3.1.4, full speed\n')
        self.assertEqual(find_card_device('GeneralPlus', cards), 'plughw:3,0')
        self.assertEqual(find_card_device('PnP', cards), 'plughw:0,0')
        self.assertIsNone(find_card_device('Razer', cards))


if __name__ == '__main__':
    unittest.main()
