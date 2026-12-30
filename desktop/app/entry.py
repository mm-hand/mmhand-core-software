"""桌面启动契约。

职责：解析唯一网页入口的启动参数。
线程：主线程。
输入：命令行。
输出：应用退出码。
状态所有权：启动配置。
禁止依赖：不得实现协议和控制算法。
"""
import argparse
import os

HAND_SIDES = ('left', 'right')


def build_parser():
    parser = argparse.ArgumentParser(description='MM-Hand 本地控制台')
    parser.add_argument('--hand', choices=HAND_SIDES, default=os.getenv('MMHAND_HAND') or 'left',
                        help='初始手别，默认使用 MMHAND_HAND，未设置时为 left')
    parser.add_argument('--no-ros2', action='store_true', help='不启动 ROS2 输入桥')
    return parser


def main(argv=None):
    parser = build_parser()
    args = parser.parse_args(argv)
    if args.hand not in HAND_SIDES:  # argparse 不检查环境变量提供的默认值。
        parser.error('MMHAND_HAND must be left or right')
    os.environ['MMHAND_HAND'] = args.hand
    from desktop.app.ui_runner import run_ui
    from desktop.core.session_log import close_session_log, log_session, start_session_log
    from desktop.paths import LOG_DIR, hand_dir
    session_path = start_session_log(str(hand_dir(LOG_DIR, args.hand)))
    if session_path:
        log_session('SESSION', f'hand={args.hand} log file {session_path}')
    try:
        return run_ui(hand_side=args.hand, ros2_enabled=not args.no_ros2)
    finally:
        close_session_log()
