# SPDX-License-Identifier: GPL-3.0-only
# Copyright (C) 2026 ibScale

import json

import pytest

from firmware.core.sysconfig import CONFIG_VERSION, SysConfig


def test_defaults_load_without_file(config):
    assert config.load() is False
    assert config.require("app.loop_ms") == 10
    assert config.overrides() == {}


def test_set_rejects_out_of_range_and_unknown(config):
    with pytest.raises(ValueError):
        config.set("app.loop_ms", 0)
    with pytest.raises(ValueError):
        config.set("app.profile", "ludicrous")
    with pytest.raises(KeyError):
        config.set("motion.no_such_key", 1)


def test_save_and_reload_round_trip(tmp_path):
    path = str(tmp_path / "sysconfig.json")
    cfg = SysConfig(config_path=path)
    cfg.set("app.profile", "fast")
    cfg.set("motion.trajectory.v_max_mm_s", 50.0)
    assert cfg.save()

    on_disk = json.loads(open(path).read())
    assert on_disk["app"] == {"profile": "fast"}

    fresh = SysConfig(config_path=path)
    assert fresh.load() is True
    assert fresh.file_version == CONFIG_VERSION
    assert fresh.require("app.profile") == "fast"
    assert fresh.require("motion.trajectory.v_max_mm_s") == 50.0


def test_load_drops_unknown_and_invalid_keys(tmp_path):
    path = tmp_path / "sysconfig.json"
    path.write_text(json.dumps({
        "_version": CONFIG_VERSION,
        "app": {"loop_ms": 9999, "profile": "gentle"},
        "motion": {"stack_size": 4096},                 # removed key: must be dropped, not fatal
    }))
    cfg = SysConfig(config_path=str(path))
    assert cfg.load() is True
    assert cfg.require("app.profile") == "gentle"       # valid override kept
    assert cfg.require("app.loop_ms") == 10             # out of range: back to default
    assert "app.loop_ms" in cfg.dropped
    assert "motion.stack_size" in cfg.dropped
    assert cfg.get("motion.stack_size") is None


def test_save_guard_defers_until_flushed(config):
    allowed = [False]
    config.save_guard = lambda: allowed[0]
    config.set("app.profile", "gentle")
    config.save()
    assert config.save_pending is True
    allowed[0] = True
    assert config.flush_pending()
    assert config.save_pending is False


def test_failed_save_is_reported(tmp_path):
    cfg = SysConfig(config_path=str(tmp_path / "missing_dir" / "sysconfig.json"))
    cfg.set("app.profile", "fast")
    assert cfg.save() is False
    assert cfg.require("app.profile") == "fast"         # still active until reboot


def test_saving_without_overrides_removes_the_file(tmp_path):
    path = tmp_path / "sysconfig.json"
    cfg = SysConfig(config_path=str(path))
    assert cfg.save()                                   # nothing to write, no file to remove
    cfg.set("app.profile", "fast")
    assert cfg.save() and path.exists()
    cfg.reset_to_defaults()
    assert cfg.save() and not path.exists()


@pytest.mark.parametrize("pwm_hz", [4000, 24000, 105000])
def test_motor_pwm_must_give_a_5khz_control_rate(config, pwm_hz):
    with pytest.raises(ValueError):
        config.set("hardware.motors.pwm_hz", pwm_hz)
    config.set("hardware.motors.pwm_hz", 20000)


def test_peel_min_pct_cannot_exceed_max_pct(config, tmp_path):
    config.set("motion.peel.max_pct", 50)
    with pytest.raises(ValueError):
        config.set("motion.peel.min_pct", 51)
    with pytest.raises(ValueError):
        config.set("motion.peel.min_pct", 60)
    config.set("motion.peel.min_pct", 50)
    with pytest.raises(ValueError):
        config.set("motion.peel.max_pct", 49)

    path = tmp_path / "sysconfig.json"
    path.write_text(json.dumps({
        "_version": CONFIG_VERSION,
        "motion": {"peel": {"min_pct": 80, "max_pct": 40}},
    }))
    loaded = SysConfig(config_path=str(path))
    assert loaded.load() is True
    assert loaded.require("motion.peel.min_pct") == 6
    assert loaded.require("motion.peel.max_pct") == 100
    assert "motion.peel.min_pct" in loaded.dropped
    assert "motion.peel.max_pct" in loaded.dropped


def test_output_encoder_clk_hz_capped_at_4mhz(config):
    config.set("hardware.output_encoder.clk_hz", 4000000)
    with pytest.raises(ValueError):
        config.set("hardware.output_encoder.clk_hz", 4000001)
    with pytest.raises(ValueError):
        config.set("hardware.output_encoder.clk_hz", 10000000)


@pytest.mark.parametrize("key", [
    "hardware.monitoring.vdc.pin",
    "hardware.monitoring.v10.pin",
    "hardware.monitoring.imon_drive_pin",
    "hardware.monitoring.imon_peel_pin",
])
def test_monitoring_adc_pins_must_be_gp26_to_gp29(config, key):
    config.set(key, 26)
    config.set(key, 29)
    with pytest.raises(ValueError):
        config.set(key, 25)
    with pytest.raises(ValueError):
        config.set(key, 30)
