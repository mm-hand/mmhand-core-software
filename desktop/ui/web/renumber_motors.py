"""Assembly ID view. Device transactions are owned by HandBackend.

职责：展示快照并提交用户操作。
线程：NiceGUI页面事件循环。
输入：后端只读快照及用户输入。
输出：原生控件和操作请求。
状态所有权：仅持有输入草稿和展示缓存。
禁止依赖：禁止串口、协议编码或直接硬件操作。
"""
from pathlib import Path
from nicegui import app, ui
from .common import label

IMAGE = Path(__file__).resolve().parents[2] / 'resources' / 'images' / 'joint_motor_ids.png'


def build(hand, act):
    if not any(getattr(route, 'path', '') == '/joint-motor-ids.png' for route in app.routes):
        app.add_static_file(url_path='/joint-motor-ids.png', local_file=IMAGE)
    inputs = {}
    buzz = {}
    results = {}
    generation = [None]

    with ui.row().classes('page-toolbar'):
        scan = ui.button('Scan (0–30)', on_click=lambda: act(hand.request_id_scan))
        scan_full = ui.button('Scan (0–253)', on_click=lambda: act(lambda: hand.request_id_scan(253)))
        rename = ui.button('Renumber All', on_click=lambda: act(lambda: hand.request_motor_renumber({key: number.value for key, number in inputs.items()})))
    motor_status = label()
    ui.label('Multiple motors with the same ID on one bus cannot be identified or renumbered separately. Connect them separately before renumbering.').classes('text-sm text-amber-800')
    ui.label('Buzz: unloaded motors only. Disconnect tendons first.').classes('text-sm font-bold text-red-800')
    ui.label('Click Buzz for 1 round trip (about 11 s total): 180° out, then 180° back. Clear the full travel and isolate motors sharing a BUS and ID. Press STOP to interrupt.').classes('text-xs text-slate-600')
    with ui.element('div').classes('renumber-motors-layout w-full'):
        with ui.column().classes('w-full min-w-0'):
            ui.label('Bus / Current ID / New ID').classes('text-sm font-semibold')
            rows = ui.column().classes('w-full')
            ui.label('Assembly target IDs are shown in the diagram. Product joint bindings remain fixed. IDs above 26 are outside the product control mapping.').classes('text-xs text-slate-500')
            ui.label('Median load: ≥200 in either direction counts once per trip. Three consecutive high results indicate a fault.').classes('text-xs text-slate-600')
        with ui.column().classes('w-full min-w-0'):
            ui.image('/joint-motor-ids.png').props('fit=contain').classes('renumber-motors-diagram')

    def refresh(snapshot):
        motor = snapshot['id_reset']['motor']
        idle = not snapshot['busy']
        ready = motor['available'] and idle
        scan.set_enabled(ready)
        scan_full.set_enabled(ready)
        editable = ready and motor['scanned']
        rename.set_enabled(editable and bool(motor['rows']))
        motor_status.set_text(motor['message'] if motor['available'] else 'Connect P4 with fresh status to reset motor IDs.')
        if generation[0] != motor['generation']:
            generation[0] = motor['generation']
            rows.clear(); inputs.clear(); buzz.clear(); results.clear()
            with rows:
                for row in motor['rows']:
                    key = (row['bus'], row['id'])
                    with ui.column().classes('w-full gap-1'):
                        with ui.row().classes('items-center gap-3'):
                            ui.label(f"BUS{row['bus']}").classes('w-12')
                            ui.label(str(row['id'])).classes('w-8')
                            value = row['id'] if row['id'] <= 252 else None
                            inputs[key] = ui.number('New ID', value=value, min=0, max=252, step=1).props('dense outlined').classes('w-24')
                            buzz[key] = ui.button('Buzz', on_click=lambda key=key: act(
                                lambda: hand.request_motor_buzz(*key))).props('dense outline')
                        results[key] = ui.label()
        for number in inputs.values():
            number.set_enabled(editable)
        for key, button in buzz.items():
            button.set_enabled(editable)
            result = motor['buzz_results'].get(f'BUS{key[0]} ID{key[1]}')
            if not result:
                text, color = 'Median load: not tested', 'text-slate-500'
            elif result.get('running'):
                text, color = 'Measuring load…', 'text-blue-800'
            elif 'error' in result:
                text, color = f"No result — {result['error']}", 'text-amber-800'
            else:
                text = (f"Outbound {result['outbound_load']} · Return {result['return_load']}"
                        f" · {result['verdict']}")
                color = 'text-amber-800' if result['high_count'] else 'text-green-800'
                if result['fault']:
                    color = 'text-red-800 font-bold'
            if results[key].text != text:
                results[key].set_text(text).classes(replace=f'text-xs {color}')
    return refresh
