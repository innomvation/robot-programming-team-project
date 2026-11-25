#!/usr/bin/env python3
"""ROS·스피커 없이 문장 목록과 재생 순서를 다시 확인한다."""

import sys
import json
import os
import tempfile
import threading
import time
from unittest.mock import patch
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ts_voice.audio import find_card_device  # noqa: E402
from ts_voice.catalog import DEFAULT_SPEECH, normalize, phrases, priority, compose_keys, fragments, read_bt_speech, missing_phrases  # noqa: E402
from ts_voice.queueing import SpeechQueue  # noqa: E402
from ts_voice.progress import Progress, DemoProgress  # noqa: E402
from ts_voice.manifest import load_manifest  # noqa: E402
from ts_voice.player import Player, Interrupted  # noqa: E402
from ts_voice.catalog import spoken_text  # noqa: E402


class VoiceTest(unittest.TestCase):
    def test_actual_demo_json_status_does_not_claim_skipped_or_failed_success(self):
        p = DemoProgress()
        def feed(**values):
            return p.feed(json.dumps(dict(state='running', table=1, people=1, item='cup', **values)))
        self.assertIn('컵을 가지러 갑니다.', feed(step='holder', message='컵 가지러 식기함으로'))
        self.assertEqual(feed(step='holder', message='컵 가지러 식기함으로'), [])
        self.assertEqual(feed(step='pick', message='컵 집기 건너뜀'), [])
        self.assertNotIn('컵을 집었습니다.', feed(step='table', message='컵 들고 1번 식탁으로'))
        self.assertEqual(feed(step='place', message='컵 놓는 중'), ['컵을 놓는 중입니다.'])
        self.assertNotIn('컵을 놓았습니다.', feed(step='place', result='fail', message='놓기 실패'))
        self.assertEqual(feed(step='place', result='ok', message='컵 놓음'), ['컵을 놓았습니다.'])
        self.assertEqual(feed(step='place', result='ok', message='컵 놓음'), [])
        self.assertEqual(p.feed('malformed'), [])
        normal = DemoProgress()
        normal.feed(json.dumps(dict(state='running', step='pick', item='cup', table=1, people=1, message='컵 집는 중')))
        self.assertEqual(normal.feed(json.dumps(dict(state='running', step='table', item='cup', table=1, people=1,
                                                    message='컵 들고 1번 식탁으로'))), ['1번 테이블로 갑니다.'])
    def test_numbers_are_spoken_in_korean_without_changing_lookup_keys(self):
        self.assertEqual(spoken_text('1번 테이블 2명 세팅 주문을 확인했습니다.'),
                         '일 번 테이블 두 명 세팅 주문을 확인했습니다.')
        self.assertEqual(spoken_text('3번 테이블 2번 자리로 갑니다.'),
                         '삼 번 테이블 이 번 자리로 갑니다.')
        self.assertEqual(spoken_text('컵을 집었습니다.'), '컵을 집었습니다.')
    def test_progress_matches_existing_bt_status_transcript(self):
        p = Progress()
        rows = [
            ('주문: 테이블 1, 1자리 → 작업 1개 (cup), 리플랜 켬', None),
            ('작업 시작: cup → table1_seat1 (남은 작업 0개)', None),
            ('이동: holder_b (0.00, 0.00, 0°)', '컵을 가지러 갑니다.'),
            ('집음: cup (이동 자세)', '컵을 집었습니다.'),
            ('이동: seat (0.00, 0.00, 0°)', '1번 테이블 1번 자리로 갑니다.'),
            ('작업 성공: cup → table1_seat1', '컵을 놓았습니다.'),
            ('이동: home (0.00, 0.00, 0°)', '제자리로 돌아갑니다.'),
            ('MISSION_DONE 주문 "1 1": 성공 1개', None),
            ('이동: seat (0.00, 0.00, 0°)', None),
        ]
        for status, expected in rows:
            self.assertEqual(p.feed(status), expected)

    def test_expiry_duplicates_and_urgent_preservation(self):
        now = [0.0]
        q = SpeechQueue(2, clock=lambda: now[0])
        q.put('진행', 3)
        q.put('진행', 3)
        q.put('도움', 1)
        now[0] = 11.0
        self.assertEqual(q.get(), '도움')
        self.assertIsNone(q.get(timeout=0))
        q.put('진행', 3)
        self.assertEqual(q.get(), '진행')

    def test_missing_manifest_or_wav_keeps_valid_files(self):
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            self.assertEqual(load_manifest(root)[0], {})
            (root / 'ok.wav').write_bytes(b'x' * 45)
            (root / 'manifest.json').write_text(json.dumps(dict(
                schema=1, fallback='missing.wav', phrases={'ok': 'ok.wav', 'bad': 'missing.wav'})))
            phrases, fallback, warnings = load_manifest(root)
            self.assertEqual(phrases, {'ok': 'ok.wav'})
            self.assertIsNone(fallback)
            self.assertTrue(warnings)

    def test_urgent_interrupt_reaps_all_outputs(self):
        class Process:
            def __init__(self):
                self.returncode = None
                self.stderr = None
            def poll(self):
                return self.returncode
            def terminate(self):
                self.returncode = -15
            def kill(self):
                self.returncode = -9
            def communicate(self):
                return b'', b''
            def wait(self):
                return self.returncode
        player = Player(['one', 'two'])
        children = [Process(), Process()]
        interrupted = []
        def run():
            try:
                player.play('/example.wav', 0)
            except Interrupted:
                interrupted.append(True)
        with patch('ts_voice.player.subprocess.Popen', side_effect=children):
            thread = threading.Thread(target=run)
            thread.start()
            until = time.monotonic() + 2
            while len(player._active) != 2 and time.monotonic() < until:
                time.sleep(0.005)
            player.interrupt()
            thread.join(2)
        self.assertFalse(thread.is_alive())
        self.assertEqual(interrupted, [True])
        self.assertTrue(all(p.poll() is not None for p in children))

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
