"""Real-time runner: steps a VirtualWard on its own thread at a fixed rate.

Rendering takes tens of milliseconds, so the robot gets its own thread and
never blocks the server's event loop. Messages in go through a thread-safe
queue; messages out go to registered listeners (called on the robot thread).
"""

from __future__ import annotations

import queue
import threading
import time
from typing import Callable

from ward_protocol.messages import Message

from .robot import VirtualWard

Listener = Callable[[Message, bytes | None], None]


class RobotRunner:
    def __init__(self, robot: VirtualWard, hz: float = 50.0) -> None:
        self.robot = robot
        self.dt = 1.0 / hz
        self.inbox: queue.Queue[Message] = queue.Queue()
        self.listeners: list[Listener] = []
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        robot.sink = self._emit

    def add_listener(self, fn: Listener) -> None:
        with self._lock:
            self.listeners.append(fn)

    def remove_listener(self, fn: Listener) -> None:
        with self._lock:
            if fn in self.listeners:
                self.listeners.remove(fn)

    def _emit(self, msg: Message, payload: bytes | None) -> None:
        with self._lock:
            ls = list(self.listeners)
        for fn in ls:
            try:
                fn(msg, payload)
            except Exception:  # a broken listener must never stop the robot
                pass

    def send(self, msg: Message) -> None:
        self.inbox.put(msg)

    def start(self) -> None:
        if self._thread and self._thread.is_alive():
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, name="virtual-ward", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=2)

    def _run(self) -> None:
        next_t = time.monotonic()
        last = time.time_ns()
        while not self._stop.is_set():
            now = time.time_ns()
            while True:
                try:
                    m = self.inbox.get_nowait()
                except queue.Empty:
                    break
                self.robot.handle(m, now)
            dt = min(0.1, (now - last) / 1e9) or self.dt
            self.robot.step(dt, now)
            last = now
            next_t += self.dt
            sleep = next_t - time.monotonic()
            if sleep > 0:
                time.sleep(sleep)
            else:
                next_t = time.monotonic()  # running behind: don't try to catch up
