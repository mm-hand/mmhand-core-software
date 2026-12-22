"""Select one timestamped calibration file under the current data directory."""
import os
from pathlib import Path
import re
import subprocess
import sys

import pytest

from desktop import paths


def test_single_environment_override_controls_runtime_paths(tmp_path):
    env = {**os.environ, 'MMHAND_DATA_DIR': str(tmp_path), 'MMHAND_LOG_DIR': str(tmp_path / 'logs')}
    code = (
        "from desktop.paths import DATA_DIR, RUN_DATA_DIR, LOG_DIR, active_calibration_path; "
        "print(DATA_DIR, RUN_DATA_DIR, LOG_DIR, active_calibration_path(), sep='\\n')"
    )
    output = subprocess.check_output([sys.executable, '-c', code], env=env, text=True)
    data, run, log, active = map(Path, output.splitlines())
    assert data == active.parent == tmp_path
    assert run == log == tmp_path / 'logs'
    assert re.fullmatch(r'calibration_[0-9]{8}_[0-9]{4}\.json', active.name)
    assert not active.exists()


def test_active_path_ignores_unrelated_files_and_refuses_ambiguous_selection(tmp_path, monkeypatch):
    monkeypatch.setattr(paths, 'DATA_DIR', tmp_path)
    active = tmp_path / 'calibration_20261010_1640.json'
    active.touch()
    (tmp_path / 'calibration_abcdefgh_1234.json').touch()
    (tmp_path / 'calibration_20261011_0130.backup.json').touch()
    (tmp_path / 'backups').mkdir()
    (tmp_path / 'backups' / 'calibration_20261012_2345.json').touch()
    assert paths.active_calibration_path() == active

    (tmp_path / 'calibration_20261013_2300.json').touch()
    with pytest.raises(ValueError):
        paths.active_calibration_path()


def test_default_data_dir_is_repo_config():
    env = dict(os.environ)
    env.pop('MMHAND_DATA_DIR', None)
    output = subprocess.check_output([sys.executable, '-c', 'from desktop.paths import DATA_DIR; print(DATA_DIR)'], env=env, text=True)
    assert Path(output.strip()) == paths.CONFIG_DIR
    assert paths.relative_display(paths.CONFIG_DIR) == 'desktop/resources/config'
