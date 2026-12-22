"""Only the JSON validated for this dialog can be loaded."""
import asyncio
import time
from types import SimpleNamespace
from unittest.mock import Mock

from nicegui import ui
import pytest

from test_native_pages import click, page
from desktop.core.application_actions import OperationResult
from desktop.ui.browser_view import build_page


def console(page):
    hand, client = page
    build_page(hand)
    timer = next(element for element in client.elements.values() if isinstance(element, ui.timer)
                 and getattr(element.callback, '__qualname__', '') == 'build_page.<locals>.refresh')
    entries = [e for e in client.elements.values() if isinstance(e, ui.button) and e.text == 'Load Calibrations']
    assert len(entries) == 2
    click(entries[0])
    dialog, = [e for e in client.elements.values() if isinstance(e, ui.dialog) and e.value]
    buttons = {e.text: e for e in dialog.descendants() if isinstance(e, ui.button)}
    assert list(buttons) == ['Choose JSON', 'Cancel', 'Load']
    assert not buttons['Load'].enabled
    upload, = [e for e in dialog.descendants() if isinstance(e, ui.upload)]
    return SimpleNamespace(hand=hand, refresh=timer.callback, dialog=dialog, entries=entries,
                           cancel=buttons['Cancel'], load=buttons['Load'], upload=upload)


def labels(view):
    return [e.text for e in view.dialog.descendants() if isinstance(e, ui.label) and e.visible and e.text]


def upload_file(upload, name, content):
    async def read():
        return content
    upload._begin_upload_handlers[0]()
    asyncio.run(upload._upload_handlers[0](SimpleNamespace(file=SimpleNamespace(name=name, read=read))))


def wait_for_inspect(hand, timeout=5.0):
    deadline = time.time() + timeout
    while time.time() < deadline:
        operations = [item for item in hand._application_operations
                      if item['name'] == 'Inspect Calibration']
        if operations and operations[-1]['status'] in ('SUCCESS', 'FAILED'):
            return operations[-1]
        time.sleep(0.02)
    raise AssertionError('Inspect Calibration did not finish')


def test_failed_inspect_shows_error_and_keeps_load_disabled(page):
    view = console(page)
    upload_file(view.upload, 'broken.json', b'not json')
    operation = wait_for_inspect(view.hand)
    assert operation['status'] == 'FAILED'
    view.refresh()
    assert 'Validation failed: ' + operation['message'] in labels(view)
    assert not view.load.enabled


def preview(view, clear=''):
    snapshot = view.hand.application_snapshot()
    view.hand.application_snapshot = lambda **_: snapshot
    view.hand.request_calibration_preview = Mock(return_value=OperationResult(True, 'inspect', ''))
    view.hand.request_calibration_import = Mock(return_value=OperationResult(True, 'save', ''))
    upload_file(view.upload, 'index.json', b'{}')
    view.hand.request_calibration_preview.assert_called_once_with('index.json', b'{}')
    snapshot['import_preview'] = dict(token='inspect', name='index.json', replace='Index · J12–15 · M15–19', clear=clear)
    operation = dict(operation_id='inspect', name='Inspect Calibration', status='RUNNING')
    snapshot['operations'] = [operation]
    view.refresh()
    assert not view.load.enabled
    operation['status'] = 'SUCCESS'
    view.refresh()
    assert view.load.enabled
    return snapshot


@pytest.mark.parametrize('clear', ['', 'J14–15 · Auto · Anchors'])
def test_both_entries_show_only_filenames_and_scope_then_load_offline(page, tmp_path, clear):
    current = tmp_path / 'calibration_20261219_0824.json'
    page[0].calibration_storage_paths = lambda: {'current': str(current)}
    view = console(page)
    assert labels(view) == ['Load Calibrations', 'Current  —']
    click(view.cancel)
    current.write_text('{}')
    click(view.entries[1])
    assert view.dialog.value
    snapshot = preview(view, clear)
    assert labels(view) == ['Load Calibrations', 'Current  ' + current.name, 'index.json',
                            'Replace  Index · J12–15 · M15–19' + ('\nClear  ' + clear if clear else '')]
    click(view.load)
    view.hand.request_calibration_import.assert_called_once_with('inspect')
    assert not view.load.enabled and view.dialog.value
    snapshot['operations'].append(dict(operation_id='save', name='Load Calibrations', status='SUCCESS'))
    snapshot['import_preview'] = None
    view.refresh()
    assert not view.dialog.value


def test_replacement_and_expired_uploads_cannot_load_a_previous_preview(page):
    view = console(page)
    snapshot = preview(view)
    view.upload._begin_upload_handlers[0]()
    view.refresh()
    assert not view.load.enabled and 'index.json' not in labels(view)
    view.hand.request_calibration_preview.return_value = OperationResult(False, None, 'Invalid JSON')
    upload_file(view.upload, 'index.json', b'bad')
    view.refresh()
    assert not view.load.enabled and 'Validation failed: Invalid JSON' in labels(view)
    preview(view)
    snapshot['import_preview']['token'] = 'another-client'
    click(view.load)  # A different preview arrived between refresh and click.
    view.hand.request_calibration_import.assert_not_called()
    assert not view.load.enabled
    assert any('expired' in text for text in labels(view))


def test_failed_save_is_reported_in_the_open_dialog(page):
    view = console(page)
    snapshot = preview(view)
    click(view.load)
    snapshot['operations'].append(dict(operation_id='save', name='Load Calibrations',
                                       status='FAILED', message='Disk full'))
    view.refresh()
    assert view.dialog.value and view.cancel.enabled and not view.load.enabled
    assert 'Load failed: Disk full' in labels(view)
