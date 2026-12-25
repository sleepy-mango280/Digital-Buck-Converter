import pytest

from buck import params


def test_override_is_applied_and_typos_are_rejected():
    assert params.load(l_out=1e-6).l_out == 1e-6
    with pytest.raises(KeyError):
        params.load(l_outt=1e-6)


def test_spice_include_preserves_precision():
    line = params.spice_include({"duty": 1 / 3})
    assert float(line.split("=")[1]) == 1 / 3
