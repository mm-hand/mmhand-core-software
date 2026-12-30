"""Drive the actual connection bar, without a device, server, or browser."""
import asyncio
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from nicegui import Client, ui

from desktop.core import application_actions
from desktop.core.hand_backend import HandBackend
from desktop.ui import browser_view


@pytest.fixture
def console(monkeypatch, tmp_path):
    monkeypatch.setattr(application_actions, 'CURRENT_PATH', tmp_path / 'parameters.json')
    monkeypatch.setattr(browser_view, 'camera_devices', lambda: {})
    hand = HandBackend()
    client = Client(ui.page('/test-hand-selector'))
    switch = Mock()
    try:
        with client:
            browser_view.build_page(hand, switch_hand=switch)
            bar = next(e for e in client.elements.values() if 'connection-bar' in e.classes)
            refresh = next(e.callback for e in client.elements.values() if isinstance(e, ui.timer)
                           and e.callback.__qualname__ == 'build_page.<locals>.refresh')
            yield hand, client, bar.default_slot.children, refresh, switch
    finally:
        client.delete()
        hand.close_application()


def test_hand_selector_is_beside_ports_and_switch_reloads_all_tabs(console, monkeypatch):
    hand, client, row, _, switch = console
    selector, p4, s3, _ = [e for e in row if isinstance(e, ui.select)]
    assert selector.options == {'left': 'Left', 'right': 'Right'}
    assert selector.enabled and selector.value == 'left'
    assert row[row.index(selector) + 1].text == 'P4'
    assert row[row.index(p4) - 1].text == 'P4' and row[row.index(s3) - 1].text == 'S3'
    other = Client(ui.page('/test-other-hand-selector'))
    clients = Mock(return_value=[client, other])
    monkeypatch.setattr(browser_view.app, 'clients', clients)
    reloaded = []
    monkeypatch.setattr(ui.navigate, 'reload', lambda: reloaded.append(ui.context.client))

    async def immediate(action, *args):
        assert not selector.enabled
        action(*args)

    monkeypatch.setattr(browser_view.run, 'io_bound', immediate)
    try:
        asyncio.run(selector._change_handlers[0](SimpleNamespace(value='right')))
        switch.assert_called_once_with(hand, 'right')
        clients.assert_called_once_with('/')
        assert reloaded == [client, other]
    finally:
        other.delete()


def test_reconnect_keeps_disconnect_available_and_blocks_switch(console, monkeypatch):
    hand, _, row, refresh, switch = console
    selector, p4, *_ = [e for e in row if isinstance(e, ui.select)]
    disconnect = row[row.index(p4) + 1]
    hand._p4_reconnect_identity = ('test',)
    refresh()
    assert not selector.enabled and not p4.enabled
    assert disconnect.enabled and disconnect.text == 'Disconnect'
    notify = Mock()
    monkeypatch.setattr(ui, 'notify', notify)
    asyncio.run(selector._change_handlers[0](SimpleNamespace(value='right')))
    switch.assert_not_called()
    assert 'Disconnect' in notify.call_args.args[0]
    hand._p4_reconnect_identity = None
    hand._calibration_operation_id = 'calibration'
    refresh()
    assert not selector.enabled
    hand._calibration_operation_id = None
    refresh()
    assert selector.enabled and selector.value == 'left'
    assert p4.enabled and disconnect.text == 'Connect'


def test_stop_stays_available_during_switch_and_from_retired_tab(console, monkeypatch):
    hand, _, row, refresh, _ = console
    stop = next(e for e in row if isinstance(e, ui.button) and e.text == '■ STOP')
    click = next(e.handler for e in stop._event_listeners.values() if e.type == 'click')
    request = Mock()
    with monkeypatch.context() as patch:
        patch.setattr(hand, 'stop_motion', request)
        patch.setattr(hand, '_hand_switch', Mock())
        refresh()
        assert stop.enabled
        click(None)
        patch.setattr(hand, '_application_closed', True)
        click(None)
        assert request.call_count == 2
