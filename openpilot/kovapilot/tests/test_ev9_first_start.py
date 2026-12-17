import pytest
from openpilot.common.params import Params
from openpilot.kovapilot.config.ev9_first_start import LONG, MARKER, initialize_longitudinal_off


@pytest.mark.parametrize("prior", [None, False, True])
def test_initial_state_and_restart(tmp_path, prior):
  p = Params(str(tmp_path))
  if prior is not None:
    p.put_bool(LONG, prior, block=True)
  initialize_longitudinal_off(p)
  assert p.get(LONG) is False and p.get(MARKER) is True
  p.put_bool(LONG, True, block=True)
  other = Params(str(tmp_path))
  initialize_longitudinal_off(other)
  assert other.get(LONG) is True
  other.put_bool(LONG, False, block=True)
  initialize_longitudinal_off(other)
  assert other.get(LONG) is False


@pytest.mark.parametrize("lost", [LONG, MARKER])
def test_incomplete_write_retries(tmp_path, monkeypatch, lost):
  p = Params(str(tmp_path))
  p.put_bool(LONG, True, block=True)
  write = p.put_bool
  with monkeypatch.context() as m:
    m.setattr(p, "put_bool", lambda k, v, block: None if k == lost else write(k, v, block=block))
    with pytest.raises(RuntimeError):
      initialize_longitudinal_off(p)
  assert not p.get_bool(MARKER)
  initialize_longitudinal_off(p)
  assert p.get(LONG) is False and p.get_bool(MARKER)
