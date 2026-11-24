"""일반 안내보다 사람 접근·도움 요청을 먼저 재생하는 대기열."""

import heapq
import threading
import time


class SpeechQueue:
    def __init__(self, normal_limit=10, normal_ttl=10.0, clock=time.monotonic):
        if normal_limit < 1:
            raise ValueError('normal_limit는 1 이상이어야 합니다')
        self.normal_limit = normal_limit
        self._pending = []
        self._next = 0
        self._closed = False
        self._condition = threading.Condition()
        self._ttl = normal_ttl
        self._clock = clock
        self._last = None

    def put(self, text, priority):
        """긴급 안내(0·1)는 절대 버리지 않는다. 일반 안내만 제한한다."""
        with self._condition:
            if self._closed:
                return False
            now = self._clock()
            self._pending = [p for p in self._pending if p[0] < 2 or now - p[3] <= self._ttl]
            heapq.heapify(self._pending)
            if self._last and self._last[0] == text and priority >= self._last[2] and now - self._last[1] <= self._ttl:
                return True
            if priority >= 2 and sum(p[0] >= 2 for p in self._pending) >= self.normal_limit:
                return False
            heapq.heappush(self._pending, (priority, self._next, text, now))
            self._last = (text, now, priority)
            self._next += 1
            self._condition.notify()
            return True

    def get(self, timeout=0.2):
        item = self.get_item(timeout)
        return item[0] if item else None

    def get_item(self, timeout=0.2):
        until = time.monotonic() + timeout
        with self._condition:
            while not self._pending and not self._closed:
                remaining = until - time.monotonic()
                if remaining <= 0:
                    return None
                self._condition.wait(remaining)
            while self._pending:
                rank, _, text, created = heapq.heappop(self._pending)
                if rank < 2 or self._clock() - created <= self._ttl:
                    return text, rank
            return None

    def close(self):
        with self._condition:
            self._closed = True
            self._condition.notify_all()
