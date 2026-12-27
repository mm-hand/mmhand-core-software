"""Quality warnings and actual device faults remain separate; preserve raw evidence.

职责：展示快照并提交后端操作。
线程：NiceGUI 页面事件循环。
输入：后端快照及用户交互。
输出：原生控件和操作请求。
状态所有权：仅目标草稿和显示缓存；设备真值归后端。
禁止依赖：禁止直接操作协议、串口和控制器。
"""
import json
from nicegui import ui
from .common import label, table, set_rows, show
from desktop.core.user_issues import issue_text

def build(hand, act):
    with ui.row().classes('page-toolbar'):
        headline = label()
    with ui.row().classes('w-full items-start flex-nowrap diagnostic-layout'):
        issues = table([('severity', 'Severity'), ('status', 'Status'), ('scope', 'Affected'), ('title', 'Problem')], 'id').classes('flex-1')
        with ui.card().classes('w-96'):
            ui.label('Selected Issue').classes('font-semibold')
            explanation = label().classes('whitespace-pre-wrap')
            with ui.expansion('Details').classes('w-full'):
                detail = ui.code('', language='json').classes('w-full')
    def select_issue(event):
        issue = event.args[1]
        explanation.set_text(issue_text(issue))
        detail.set_content(json.dumps(issue.get('details', {}), indent=2, default=str))
    issues.on('rowClick', select_issue)
    ui.label('Operation History').classes('font-semibold')
    operations = table([(k, k.title()) for k in ('time', 'name', 'scope', 'phase', 'status', 'message')], 'operation_id')
    with ui.expansion('Sample clocks').classes('w-full'):
        sync = label()
        samples = table([('source', 'Stream'), ('s3_us', 'S3 sample (µs)'), ('start_us', 'P4 start (µs)'),
                         ('p4_us', 'P4 sample (µs)'), ('host_unix_us', 'Host Unix (µs)'),
                         ('packet_p4_ms', 'P4 packet (ms)'), ('can_rtt_us', 'CAN RTT (µs)')], 'source')
    codes = {}
    for title in ['Task Runtime', 'Routes', 'Fingerprint', 'Raw Snapshot']:
        with ui.expansion(title).classes('w-full'):
            if title == 'Task Runtime':
                ui.switch('Subscribe to task diagnostics', on_change=lambda e: act(lambda: hand.request_task_diagnostics(e.value)))
            codes[title] = ui.code('', language='json').classes('w-full')
    def refresh(snapshot):
        diag = snapshot['diagnostics']
        headline.set_text(f"Motors: {sum(m['online'] is True for m in snapshot['motors'])}/27   Encoders: {sum(j['encoder'] == 'ONLINE' for j in snapshot['joints'])}/21   Owner: {diag['owner']}   Status age: {diag['status_age_ms']}ms")
        set_rows(issues, [dict(issue, id=f'{issue["category"]}:{issue["status"]}') for issue in snapshot.get('user_issues', [])])
        set_rows(operations, [dict(op, message=(op.get('user_issue') or {}).get('title', op.get('message', ''))) for op in snapshot['operations']])
        clocks = diag['sample_clocks']
        def status(link):
            return f"Synced · RTT {clocks[link + '_rtt_us']} µs" if clocks[link + '_synced'] else 'Not synced'
        sync.set_text(f"S3 → P4 (CAN)   {status('can')}       P4 → Host (USB)   {status('usb')}"
                      f"       Tactile source   {clocks['tactile_source']}")
        rows = []
        for key, title in [('raw', 'Raw encoders'), ('mapped', 'Joint angles'),
                           ('abs', 'Servo ABS'), ('telem', 'Servo telemetry'),
                           ('tactile_summary', 'Tactile summary'), ('tactile_full', 'Tactile full')]:
            sample = clocks['samples'].get(key, {})
            rows.append(dict(source=title, **{field: show(sample.get(field)) for field in
                             ('s3_us', 'start_us', 'p4_us', 'host_unix_us', 'packet_p4_ms', 'can_rtt_us')}))
        set_rows(samples, rows)
        for title, value in [('Task Runtime', diag['tasks']), ('Routes', diag['routes']), ('Fingerprint', diag['fingerprint']), ('Raw Snapshot', diag)]:
            text = json.dumps(value, indent=2, default=str)
            if codes[title].content != text:
                codes[title].set_content(text)
    return refresh
