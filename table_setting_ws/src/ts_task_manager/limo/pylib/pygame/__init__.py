"""LIMO 컨테이너용 pygame 대역 (화면 없음, 11/25). py_bt_ros 의 bt_runner 는 화면을 안 켜도 pygame.time.Clock().tick 으로
tick 간격을 맞추고 event.get 을 부른다. ts_apps 컨테이너에는 pip·pygame 이 없어서 그 두 가지만 흉내 낸다 (시각화는 쓰지 않음)."""
import time as _t

QUIT, KEYDOWN, RESIZABLE, K_ESCAPE, K_q, K_p = 256, 768, 16, 27, 113, 112


def init():
    return (0, 0)


def quit():
    pass


class _Clock:
    def __init__(self):
        self._last = None

    def tick(self, fps=0):
        now = _t.monotonic()
        if fps and self._last is not None:
            wait = 1.0 / fps - (now - self._last)
            if wait > 0:
                _t.sleep(wait)
                now = _t.monotonic()
        self._last = now
        return 0


class time:  # noqa: N801  (pygame.time 처럼 쓰려고)
    Clock = _Clock


class event:  # noqa: N801
    @staticmethod
    def get():
        return []


class display:  # noqa: N801
    @staticmethod
    def set_mode(*a, **k):
        raise RuntimeError('pygame 대역: 화면 없음 (bt_visualiser.enabled 를 false 로)')

    @staticmethod
    def flip():
        pass
