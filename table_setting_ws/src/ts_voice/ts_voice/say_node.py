"""BT의 /ts/say 문장을 미리 만든 WAV 또는 동적 한국어 음성으로 재생한다."""

import json
import shutil
import subprocess
import threading
from pathlib import Path

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from ts_voice.audio import find_card_device
from ts_voice.catalog import DEFAULT_SPEECH, normalize, priority, progress_phrases, compose_keys, missing_phrases, read_bt_speech
from ts_voice.queueing import SpeechQueue


class SayNode(Node):
    def __init__(self):
        super().__init__('ts_voice')
        self.declare_parameter('voice_dir', '~/.local/share/ts_voice')
        self.declare_parameter('alsa_device', 'default')
        self.declare_parameter('alsa_card_name', 'GeneralPlus,USB PnP Audio Device')   # 쉼표로 여러 개 = 스피커 여러 대에 동시에
        self.declare_parameter('queue_size', 10)
        self.declare_parameter('dynamic_voice', 'ko')
        self.declare_parameter('dynamic_speed', 145)
        self.declare_parameter('person_near', DEFAULT_SPEECH['person_near'])
        self.declare_parameter('bt_config', '')
        self._voice_dir = Path(str(self.get_parameter('voice_dir').value)).expanduser()
        fallback = str(self.get_parameter('alsa_device').value)
        names = [n.strip() for n in str(self.get_parameter('alsa_card_name').value).split(',') if n.strip()]
        devices = []
        for n in names or ['']:
            d = self._resolve_device(n, None)
            if d and d not in devices:
                devices.append(d)
        self._devices = devices or [fallback]
        self._device = ', '.join(self._devices)
        self._voice = str(self.get_parameter('dynamic_voice').value)
        self._speed = int(self.get_parameter('dynamic_speed').value)
        self._person_near = str(self.get_parameter('person_near').value)
        self._messages = SpeechQueue(int(self.get_parameter('queue_size').value))
        self._stop = threading.Event()
        if not 80 <= self._speed <= 300:
            raise ValueError('dynamic_speed는 80~300이어야 합니다')
        if shutil.which('aplay') is None:
            raise RuntimeError('aplay 실행 파일이 없습니다')
        manifest = json.loads((self._voice_dir / 'manifest.json').read_text(encoding='utf-8'))
        if manifest.get('schema') != 1:
            raise ValueError('음성 목록 형식(schema)을 확인하세요')
        self._phrases = manifest['phrases']
        self._fallback = self._voice_dir / manifest['fallback']
        if not self._fallback.is_file() or any(
                not (self._voice_dir / name).is_file() for name in self._phrases.values()):
            raise FileNotFoundError('음성 목록에 적힌 WAV 파일이 없습니다')
        bt_config = str(self.get_parameter('bt_config').value)
        speech = read_bt_speech(bt_config) if bt_config else None
        missing = missing_phrases(speech, self._phrases)
        if missing:
            self.get_logger().warning(f'사전 생성되지 않은 안내 {len(missing)}개: {missing}')
        self._dynamic_available = shutil.which('espeak-ng') is not None
        if not self._dynamic_available:
            self.get_logger().warning('espeak-ng가 없습니다: 목록 밖 도움 요청은 기본 안내로 대체됩니다')
        self._worker = threading.Thread(target=self._speak_loop, daemon=True)
        self.create_subscription(String, '/ts/say', self._on_say, 10)
        self._worker.start()
        self.get_logger().info(f'/ts/say 음성 안내 준비 완료 (출력 장치: {self._device})')

    def _resolve_device(self, card_name, fallback):
        """카드 번호는 USB 연결 순서에 따라 바뀌므로 카드 이름으로 출력 장치를 찾는다."""
        if not card_name:
            return fallback
        try:
            device = find_card_device(card_name, Path('/proc/asound/cards').read_text())
        except OSError:
            device = None
        if device is None:
            self.get_logger().warning(f"'{card_name}' 오디오 카드를 찾지 못했습니다")
            return fallback
        return device

    def _on_say(self, message):
        phrase = message.data.strip()
        if not phrase:
            return
        rank = 3 if normalize(phrase) in {normalize(p) for p in progress_phrases()} else priority(phrase, self._person_near)
        if not self._messages.put(phrase, rank):
            self.get_logger().warning('일반 안내 대기열이 가득 차 문장을 버렸습니다')

    def _play(self, wav, data=None):
        """찾은 스피커 모두에 동시에 재생한다 (하나라도 실패하면 예외)."""
        procs = []
        for dev in self._devices:
            cmd = ['aplay', '-q', '-D', dev] + ([] if data is not None else [str(wav)])
            procs.append(subprocess.Popen(cmd, stdin=subprocess.PIPE if data is not None else None,
                                          stdout=subprocess.DEVNULL, stderr=subprocess.PIPE))
        errs = []
        for dev, pr in zip(self._devices, procs):
            try:
                _, err = pr.communicate(input=data, timeout=30)
            except subprocess.TimeoutExpired:
                pr.kill()
                raise
            if pr.returncode != 0:
                errs.append(f'{dev}: {err.decode(errors="ignore").strip()}')
        if errs:
            raise subprocess.CalledProcessError(1, 'aplay', stderr='; '.join(errs))

    def _speak_loop(self):
        while not self._stop.is_set():
            phrase = self._messages.get()
            if phrase is None:
                continue
            name = self._phrases.get(normalize(phrase))
            try:
                if name is not None:
                    self._play(self._voice_dir / name)
                elif (parts := compose_keys(phrase, self._phrases)):
                    for part in parts:
                        self._play(self._voice_dir / self._phrases[part])
                elif self._dynamic_available:
                    self.get_logger().warning(f'목록 밖 문장을 동적 합성합니다: {phrase}')
                    wav = subprocess.run(
                        ['espeak-ng', '-v', self._voice, '-s', str(self._speed), '--stdout', phrase],
                        capture_output=True, timeout=30, check=True,
                    ).stdout
                    self._play(None, data=wav)
                else:
                    self.get_logger().error(f'목록 밖 문장을 읽지 못해 기본 안내를 재생합니다: {phrase}')
                    self._play(self._fallback)
                self.get_logger().info(f'음성 재생 완료: {phrase}')
            except (OSError, subprocess.CalledProcessError, subprocess.TimeoutExpired) as exc:
                self.get_logger().error(f'음성 출력 실패: {exc}')

    def destroy_node(self):
        self._stop.set()
        self._messages.close()
        self._worker.join(timeout=1)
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
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
