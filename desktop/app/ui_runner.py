"""本地网页应用装配契约。

职责：创建唯一后台、网页和可选 ROS2 桥；默认 HTTP 端口被占用时自动顺延。
线程：网页事件循环及后台服务线程。
输入：启动选项。
输出：本地控制台和关闭结果。
状态所有权：进程生命周期，设备状态属于 HandBackend。
禁止依赖：不得实现协议、标定和机械控制算法。
"""
import os
import socket
from threading import Lock

from desktop.core.hand_backend import HandBackend
from desktop.core.session_log import switch_session_log
from desktop.replay.replay_service import ReplayService
from desktop.ros2.joint_targets import Ros2JointTargetBridge

UI_PORT_SCAN_SPAN = 50


def resolve_ui_port(host='127.0.0.1', preferred=8080, span=UI_PORT_SCAN_SPAN):
    """从首选端口起依次探测可用 HTTP 端口，全部被占用时报错。"""
    for candidate in range(preferred, preferred + span):
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as probe:
            # POSIX 下与 uvicorn 绑定行为一致，忽略 TIME_WAIT 残留；
            # Windows 的 SO_REUSEADDR 语义不同，不设置。
            if os.name == 'posix':
                probe.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            try:
                probe.bind((host, candidate))
            except OSError:
                continue
        return candidate
    raise RuntimeError(
        f'No free HTTP port on {host} within {preferred}-{preferred + span - 1}'
    )


class _HandSession:
    """All browser tabs share one active backend and its motion sources."""

    def __init__(self, hand, ros2_enabled):
        self.hand = hand
        self._lock = Lock()
        self._ros2_enabled = ros2_enabled
        self._bridge = None
        self._closed = False
        hand.open_application(replay_service=ReplayService(hand))
        self._start_bridge()

    def _start_bridge(self):
        if not self._ros2_enabled:
            self.hand.set_ros_availability(False, 'Disabled by --no-ros2')
            return
        try:
            self._bridge = Ros2JointTargetBridge(self.hand)
            self._bridge.start()
        except Exception as exc:
            self.hand.set_ros_availability(False, f'ROS2 unavailable: {exc}')
        else:
            self.hand.set_ros_availability(True)

    def switch(self, expected, side):
        with self._lock:
            if self._closed or expected is not self.hand:
                raise RuntimeError('This hand session is closed. Reload the page.')
            if side == expected.hand_side:
                return
            reason = expected.hand_switch_blocker()
            if reason:
                raise RuntimeError(reason)
            # Prepare storage before retiring the old hand. A failed load must not
            # leave the UI without a usable backend. No port opens on startup.
            replacement = HandBackend(hand_side=side)
            try:
                replacement.open_application(replay_service=ReplayService(replacement))
                expected.switch_to(replacement)
            except Exception:
                replacement.close_application(for_hand_switch=True)
                raise
            self.hand = replacement
            try:
                if self._bridge:
                    self._bridge.stop()
            except Exception as exc:
                replacement.set_ros_availability(False, f'ROS2 stop failed: {exc}')
            else:
                self._bridge = None
                self._start_bridge()
            switch_session_log(side)

    def close(self):
        # A switch holds this lock across USB re-enumeration. STOP must not wait behind it.
        if self._lock.locked() and not self._closed:
            self.hand.stop_motion(emergency=True, source='application shutdown')
        with self._lock:
            if self._closed:
                return
            self._closed = True
            try:
                if self._bridge:
                    self._bridge.stop()
            finally:
                self.hand.close_application()


def run_ui(*, hand_side='left', ros2_enabled=True, backend=None, show=True, port=8080):
    from nicegui import app, ui, run
    from desktop.ui.browser_view import PALM, VISUAL, build_page
    session = _HandSession(backend or HandBackend(hand_side=hand_side), ros2_enabled)

    def shutdown():
        try:
            session.close()
        finally:
            try:
                PALM.close()
            finally:
                VISUAL.close()

    try:
        @ui.page('/')
        def index(view: str = ''):
            build_page(session.hand, view=view, switch_hand=session.switch)

        async def on_shutdown():
            await run.io_bound(shutdown)

        app.on_shutdown(on_shutdown)
        bound_port = resolve_ui_port(preferred=port)
        if bound_port != port:
            print(f'[desktop] HTTP port {port} is occupied; serving on port {bound_port} instead')
        ui.run(host='127.0.0.1', port=bound_port, show=show, reload=False,
               title='MM-Hand GUI', favicon='🖐️')
    finally:
        shutdown()
    return 0
