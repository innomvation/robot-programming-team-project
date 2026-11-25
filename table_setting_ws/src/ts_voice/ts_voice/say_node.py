"""BT 문장 및 진행 사건을 받아 한국어 안내를 재생한다."""
import json
import shutil
import subprocess
import tempfile
import threading
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from ts_voice.audio import find_card_device
from ts_voice.catalog import (DEFAULT_SPEECH, normalize, priority, progress_phrases,
                              compose_keys, missing_phrases, read_bt_speech)
from ts_voice.manifest import load_manifest
from ts_voice.player import Player, Interrupted
from ts_voice.progress import Progress, DemoProgress
from ts_voice.queueing import SpeechQueue


class SayNode(Node):
    def __init__(self):
        super().__init__('ts_voice')
        defaults = dict(voice_dir='~/.local/share/ts_voice', alsa_device='pulse',
                        alsa_card_name='', queue_size=10, normal_ttl=10.0,
                        dynamic_voice='ko', dynamic_speed=145,
                        person_near=DEFAULT_SPEECH['person_near'], bt_config='',
                        progress_from_status=True, status_topic='/ts/status',
                        demo_progress_from_status=True, demo_status_topic='/ts/demo/status')
        for key, value in defaults.items():
            self.declare_parameter(key, value)
        val = lambda key: self.get_parameter(key).value
        self._voice_dir = Path(str(val('voice_dir'))).expanduser()
        self._person_near = str(val('person_near'))
        self._voice, self._speed = str(val('dynamic_voice')), int(val('dynamic_speed'))
        if not 80 <= self._speed <= 300:
            raise ValueError('dynamic_speed는 80~300이어야 합니다')
        if not shutil.which('aplay'):
            raise RuntimeError('aplay가 없습니다. 시스템 담당자에게 문의하세요.')
        devices = []
        for name in str(val('alsa_card_name')).split(','):
            if not name.strip():
                continue
            try:
                device = find_card_device(name.strip(), Path('/proc/asound/cards').read_text())
            except OSError:
                device = None
            if device and device not in devices:
                devices.append(device)
            elif not device:
                self.get_logger().warning(f'출력 카드를 찾지 못함: {name}')
        devices = devices or [str(val('alsa_device'))]
        self._player = Player(devices)
        self._phrases, self._fallback, warnings = load_manifest(self._voice_dir)
        for warning in warnings:
            self.get_logger().warning(warning)
        self._speech = DEFAULT_SPEECH
        if val('bt_config'):
            try:
                self._speech = {**DEFAULT_SPEECH, **read_bt_speech(str(val('bt_config')))}
            except (OSError, ValueError, KeyError, TypeError) as exc:
                self.get_logger().error(f'BT 설정 읽기 실패: {exc}')
        missing = missing_phrases(self._speech, self._phrases)
        if missing:
            self.get_logger().warning(f'누락된 안내 {len(missing)}개: {missing}')
        self._dynamic = shutil.which('espeak-ng')
        if not self._dynamic:
            self.get_logger().warning('eSpeak NG 없음: 고정 문장·조각 WAV 사용, 미지원 문장은 오류와 기본 안내')
        self._progress = Progress()
        self._demo_progress = DemoProgress()
        self._progress_keys = {normalize(p) for p in progress_phrases()}
        self._messages = SpeechQueue(int(val('queue_size')), float(val('normal_ttl')))
        self._stop = threading.Event()
        self._last_input = None
        self.create_subscription(String, '/ts/say', self._on_say, 10)
        self.create_subscription(String, '/ts/say_urgent', self._on_urgent, 10)
        if val('progress_from_status'):
            self.create_subscription(String, str(val('status_topic')), self._on_status, 10)
        if val('demo_progress_from_status'):
            self.create_subscription(String, str(val('demo_status_topic')), self._on_demo_status, 10)
        self._worker = threading.Thread(target=self._speak_loop, daemon=True)
        self._worker.start()
        self.get_logger().info(f'/ts/say 준비 완료 (출력 {devices}, ROS 도메인은 BT와 같아야 함)')

    def _enqueue(self, text, rank):
        now = time.monotonic()
        if self._last_input and self._last_input[0] == text and rank >= self._last_input[2] and now - self._last_input[1] <= 10:
            return
        self._last_input = (text, now, rank)
        if rank == 0:
            # 새 안전 안내가 현재 재생/조각 연결을 중단한다.
            self._player.interrupt()
        if not self._messages.put(text, rank):
            self.get_logger().warning('안내 대기열 초과 또는 종료 상태: 문장 폐기')

    def _on_say(self, msg):
        text = msg.data.strip()
        if not text:
            return
        rank = None
        if text.startswith('{'):
            try:
                event = json.loads(text)
                key, args = event['key'], event.get('args', {})
                ranks = {'person_near': 0, 'help': 1, 'progress': 3,
                         'order_ok': 2, 'start': 2, 'done': 2}
                rank = ranks[key]
                if key in self._speech:
                    text = self._speech[key].format(**args)
                else:
                    text = args['text']
                if not isinstance(text, str) or not text.strip():
                    raise ValueError('text는 비어 있지 않은 문자열이어야 합니다')
            except (ValueError, KeyError, TypeError, AttributeError) as exc:
                self.get_logger().error(f'안내 사건 형식 오류: {exc}')
                return
        if rank is None:
            rank = 3 if normalize(text) in self._progress_keys else priority(text, self._person_near)
        self._enqueue(text, rank)

    def _on_urgent(self, msg):
        if msg.data.strip():
            self._enqueue(msg.data.strip(), 0)

    def _on_status(self, msg):
        text = self._progress.feed(msg.data)
        if text:
            self._enqueue(text, 3)

    def _on_demo_status(self, msg):
        for text in self._demo_progress.feed(msg.data):
            self._enqueue(text, 2 if '주문을 확인했습니다' in text else 3)

    def _synth(self, text, path, epoch):
        process = subprocess.Popen([self._dynamic, '-v', self._voice, '-s', str(self._speed),
                                    '-w', str(path), text], stdout=subprocess.DEVNULL,
                                   stderr=subprocess.DEVNULL)
        deadline = time.monotonic() + 30
        try:
            while process.poll() is None:
                if epoch != self._player.epoch:
                    raise Interrupted()
                if time.monotonic() > deadline:
                    raise TimeoutError('동적 합성 30초 초과')
                time.sleep(0.02)
            if process.returncode:
                raise RuntimeError('동적 음성 합성 실패')
        finally:
            if process.poll() is None:
                process.kill()
            process.wait()

    def _speak_loop(self):
        while not self._stop.is_set():
            epoch = self._player.epoch
            item = self._messages.get_item()
            if item is None:
                continue
            text, rank = item
            if rank == 0:
                epoch = self._player.epoch
            try:
                parts = compose_keys(text, self._phrases)
                if parts:
                    for key in parts:
                        self._player.play(self._voice_dir / self._phrases[key], epoch)
                elif self._dynamic:
                    with tempfile.TemporaryDirectory(prefix='ts-voice-') as temp:
                        path = Path(temp) / 'speech.wav'
                        self._synth(text, path, epoch)
                        self._player.play(path, epoch)
                else:
                    self.get_logger().error(f'미지원 문장: {text}')
                    if self._fallback:
                        self._player.play(self._fallback, epoch)
                    continue
                self.get_logger().info(f'음성 재생 완료: {text}')
            except Interrupted:
                self.get_logger().info('긴급 안내 또는 종료로 이전 재생 중단')
            except (OSError, RuntimeError, TimeoutError) as exc:
                self.get_logger().error(f'음성 출력 실패: {exc}')

    def destroy_node(self):
        self._stop.set()
        self._messages.close()
        self._player.interrupt()
        self._worker.join(timeout=2)
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = SayNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
