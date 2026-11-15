"""BT의 /ts/say 문장을 오프라인 한국어 음성으로 순서대로 재생한다."""

import queue
import shutil
import subprocess
import threading

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class SayNode(Node):
    def __init__(self):
        super().__init__('ts_voice')
        self.declare_parameter('voice', 'ko')
        self.declare_parameter('speed', 145)
        self.declare_parameter('alsa_device', 'default')
        self.declare_parameter('queue_size', 10)
        self._voice = str(self.get_parameter('voice').value)
        self._speed = int(self.get_parameter('speed').value)
        self._device = str(self.get_parameter('alsa_device').value)
        queue_size = int(self.get_parameter('queue_size').value)
        if not 80 <= self._speed <= 300 or queue_size < 1:
            raise ValueError('speed는 80~300, queue_size는 1 이상이어야 합니다')
        for command in ('espeak-ng', 'aplay'):
            if shutil.which(command) is None:
                raise RuntimeError(f'{command} 실행 파일이 없습니다')
        self._messages = queue.Queue(maxsize=queue_size)
        self._stop = threading.Event()
        self._worker = threading.Thread(target=self._speak_loop, daemon=True)
        self.create_subscription(String, '/ts/say', self._on_say, 10)
        self._worker.start()
        self.get_logger().info('/ts/say 음성 안내 준비 완료')

    def _on_say(self, message):
        phrase = message.data.strip()
        if not phrase:
            return
        if len(phrase) > 200:
            self.get_logger().warning('200자 초과 문장을 버렸습니다')
            return
        try:
            self._messages.put_nowait(phrase)
        except queue.Full:
            self.get_logger().warning('음성 대기열이 가득 차 문장을 버렸습니다')

    def _speak_loop(self):
        while not self._stop.is_set():
            try:
                phrase = self._messages.get(timeout=0.2)
            except queue.Empty:
                continue
            try:
                wav = subprocess.run(
                    ['espeak-ng', '-v', self._voice, '-s', str(self._speed),
                     '--stdout', phrase],
                    capture_output=True, timeout=20, check=True,
                ).stdout
                subprocess.run(
                    ['aplay', '-q', '-D', self._device], input=wav,
                    capture_output=True, timeout=30, check=True,
                )
            except (OSError, subprocess.CalledProcessError, subprocess.TimeoutExpired) as exc:
                self.get_logger().error(f'음성 출력 실패: {exc}')
            finally:
                self._messages.task_done()

    def destroy_node(self):
        self._stop.set()
        self._worker.join(timeout=1)
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = SayNode()
        rclpy.spin(node)
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()
