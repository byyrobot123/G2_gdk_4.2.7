"""进程级 GDK 4.2.7 会话管理，确保同进程多模块共存时只初始化一次、退出时统一释放。

说明：
- 早期 GDK 2.x 封装中，`G2Robot` / `G2Camera` / `G2TF` / `G2Slam` 各自调用
  `gdk_init()` 和 `gdk_release()`，同一进程同时实例化两个类时会出现重复初始化
  或某个对象析构时误释放全局 GDK 会话的问题。
- 使用 `GDKHandle` 后，同进程内所有模块共享同一个 GDK 会话，支持 `with` 上下文管理，
  并在进程正常退出时由 `atexit` 统一释放。
"""

from __future__ import annotations

import atexit
import threading
import warnings

_LOCK = threading.RLock()
_INITIALIZED = False
_ACTIVE_HANDLES = 0
_SHUTDOWN_REGISTERED = False


def _shutdown_gdk() -> None:
    """进程退出时释放已初始化的全局 GDK 会话。"""
    global _INITIALIZED
    with _LOCK:
        if not _INITIALIZED:
            return
        try:
            import agibot_gdk

            res = agibot_gdk.gdk_release()
            if res != agibot_gdk.GDKRes.kSuccess:
                warnings.warn(f"GDK 资源释放返回异常状态: {res}", RuntimeWarning)
        except Exception as exc:  # pragma: no cover
            warnings.warn(f"GDK 资源释放失败: {exc}", RuntimeWarning)
        finally:
            _INITIALIZED = False


def ensure_gdk_init() -> None:
    """确保当前进程已完成一次 GDK 初始化（线程安全，可重复调用）。"""
    global _INITIALIZED, _SHUTDOWN_REGISTERED
    with _LOCK:
        if _INITIALIZED:
            return
        import agibot_gdk

        res = agibot_gdk.gdk_init()
        if res != agibot_gdk.GDKRes.kSuccess:
            raise RuntimeError(f"GDK 初始化失败，返回码: {res}")
        _INITIALIZED = True
        if not _SHUTDOWN_REGISTERED:
            atexit.register(_shutdown_gdk)
            _SHUTDOWN_REGISTERED = True


def is_gdk_initialized() -> bool:
    """返回当前进程是否已通过本会话管理器完成 GDK 初始化。"""
    with _LOCK:
        return _INITIALIZED


def release_gdk_now() -> None:
    """手动立即释放全局 GDK 会话（通常不需要调用，除非确认不再使用任何 GDK 对象）。"""
    global _ACTIVE_HANDLES
    with _LOCK:
        _ACTIVE_HANDLES = 0
    _shutdown_gdk()


class GDKHandle:
    """单个模块持有的 GDK 会话句柄（仅统计本进程引用计数，不提前销毁全局 GDK）。"""

    def __init__(self, manage_gdk: bool = True) -> None:
        self._manage_gdk = bool(manage_gdk)
        self._acquired = False
        if self._manage_gdk:
            self.acquire()

    def acquire(self) -> None:
        global _ACTIVE_HANDLES
        with _LOCK:
            if self._acquired:
                return
            ensure_gdk_init()
            _ACTIVE_HANDLES += 1
            self._acquired = True

    def release(self) -> None:
        global _ACTIVE_HANDLES
        with _LOCK:
            if not self._acquired:
                return
            _ACTIVE_HANDLES = max(0, _ACTIVE_HANDLES - 1)
            self._acquired = False

    @property
    def active(self) -> bool:
        return self._acquired

    def __enter__(self) -> "GDKHandle":
        self.acquire()
        return self

    def __exit__(self, exc_type, exc_val, exc_tb) -> None:
        self.release()

    def __del__(self) -> None:
        try:
            self.release()
        except Exception:
            pass
