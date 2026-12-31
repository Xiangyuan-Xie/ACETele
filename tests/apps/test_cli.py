"""Exercise the installed CLI and isolated metadata handshake, with no hardware."""

import json
from pathlib import Path

import pytest

from acetele.apps.cli import main
from acetele.config import load_config

EXAMPLES = Path(__file__).resolve().parents[2] / "examples"


def test_static_report_shows_ace_bus_limitations(capsys):
    assert main(["check", "--config", str(EXAMPLES / "ace/follower.toml")]) == 0
    output = capsys.readouterr().out
    assert "Offline check passed" in output and "joint_4" in output
    assert "identity unverified" in output and "external_estop" in output
    assert "% estimated utilization" in output


def test_machine_readable_capabilities_do_not_expose_local_config(capsys):
    assert main(["check", "--config", str(EXAMPLES / "d1t/nano.toml"), "--json"]) == 0
    result = capsys.readouterr().out
    report = json.loads(result)
    assert report["session"]["device"] == "d1t_nano"
    assert report["capabilities"]["translation_axes"] == ["x", "z"]
    assert "/tmp/" not in result
    assert any("not contacted" in note for note in report["notes"])


def test_bad_option_fails_before_device_open(tmp_path, capsys):
    config = tmp_path / "typo.toml"
    config.write_text('[session]\nrole="follower"\n[robot]\nmodel="ace_follower"\nport="typo"')
    with pytest.raises(SystemExit) as error:
        main(["check", "--config", str(config)])
    assert error.value.code == 1
    assert "unknown ACE options: port" in capsys.readouterr().err


@pytest.mark.parametrize(
    "options",
    ["transport=[]", "hz=true", "hz=inf", 'deployment="unknown"', "[web]\nmodel_dir=1"],
)
def test_invalid_session_options_are_actionable(tmp_path, options):
    config = tmp_path / "invalid.toml"
    config.write_text('[session]\nrole="leader"\n' + options + '\n[input]\ntype="keyboard"')
    with pytest.raises(ValueError):
        load_config(config)


def test_keygen_preserves_an_existing_identity(tmp_path, capsys):
    args = ["keygen", "--directory", str(tmp_path), "--name", "leader"]
    assert main(args) == 0
    private = tmp_path / "leader.key_secret"
    public = tmp_path / "leader.key"
    assert private.stat().st_mode & 0o777 == 0o600
    originals = (private.read_bytes(), public.read_bytes())
    with pytest.raises(SystemExit):
        main(args)
    assert (private.read_bytes(), public.read_bytes()) == originals
    public.unlink()
    with pytest.raises(SystemExit):
        main(args)
    assert not public.exists() and private.read_bytes() == originals[0]
    assert "secret-key =" not in capsys.readouterr().out
