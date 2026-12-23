"""Unit test untuk kontroler PID."""

import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from robot_control.pid import PID  # noqa: E402


def test_proporsional_saja():
    pid = PID(kp=2.0, ki=0.0, kd=0.0)
    # error = 10 - 4 = 6, output = 2 * 6 = 12
    assert pid.update(10.0, 4.0, 0.1) == pytest.approx(12.0)


def test_integral_terakumulasi():
    pid = PID(kp=0.0, ki=1.0, kd=0.0)
    pid.update(1.0, 0.0, 0.5)              # integral = 0.5
    out = pid.update(1.0, 0.0, 0.5)        # integral = 1.0
    assert out == pytest.approx(1.0)


def test_derivatif_nol_di_langkah_pertama():
    pid = PID(kp=0.0, ki=0.0, kd=1.0)
    assert pid.update(5.0, 0.0, 0.1) == pytest.approx(0.0)


def test_derivatif_mengikuti_perubahan_error():
    pid = PID(kp=0.0, ki=0.0, kd=1.0)
    pid.update(5.0, 0.0, 0.1)              # error = 5
    out = pid.update(5.0, 2.0, 0.1)        # error = 3, de/dt = -20
    assert out == pytest.approx(-20.0)


def test_output_tersaturasi():
    pid = PID(kp=100.0, ki=0.0, kd=0.0, out_min=-12.0, out_max=12.0)
    assert pid.update(10.0, 0.0, 0.01) == pytest.approx(12.0)
    assert pid.update(-10.0, 0.0, 0.01) == pytest.approx(-12.0)


def test_reset_mengosongkan_integral():
    pid = PID(kp=0.0, ki=1.0, kd=0.0)
    pid.update(1.0, 0.0, 1.0)
    pid.reset()
    assert pid.integral == 0.0
    assert pid.prev_error is None


def test_parameter_tidak_valid():
    with pytest.raises(ValueError):
        PID(1.0, 0.0, 0.0, out_min=5.0, out_max=-5.0)
    with pytest.raises(ValueError):
        PID(1.0, 0.0, 0.0).update(1.0, 0.0, 0.0)


# ---------------------------------------------------------------------------
# Unit test anti-windup
# ---------------------------------------------------------------------------

def test_tanpa_anti_windup_integral_terus_menumpuk():
    pid = PID(kp=0.0, ki=1.0, kd=0.0, out_min=-1.0, out_max=1.0,
              anti_windup=False)
    for _ in range(100):
        pid.update(10.0, 0.0, 0.1)         # output mentok di 1.0
    # integral terus bertambah walaupun output sudah tersaturasi
    assert pid.integral == pytest.approx(100.0)


def test_anti_windup_menahan_integral_saat_saturasi():
    pid = PID(kp=0.0, ki=1.0, kd=0.0, out_min=-1.0, out_max=1.0,
              anti_windup=True)
    for _ in range(100):
        out = pid.update(10.0, 0.0, 0.1)
    assert out == pytest.approx(1.0)
    # integral berhenti tepat sebelum output melewati batas
    assert pid.integral <= 1.0


def test_anti_windup_cepat_lepas_dari_saturasi():
    """Setelah error berbalik tanda, output harus segera turun dari batas."""
    hasil = {}
    for aw in (False, True):
        pid = PID(kp=0.0, ki=1.0, kd=0.0, out_min=-1.0, out_max=1.0,
                  anti_windup=aw)
        for _ in range(100):
            pid.update(10.0, 0.0, 0.1)     # fase saturasi
        hasil[aw] = pid.update(0.0, 10.0, 0.1)  # error berbalik: -10
    assert hasil[False] == pytest.approx(1.0)   # masih tertahan di batas atas
    assert hasil[True] < 1.0                    # sudah turun dari batas


def test_integral_tetap_berjalan_saat_tidak_saturasi():
    pid = PID(kp=0.0, ki=1.0, kd=0.0, out_min=-100.0, out_max=100.0,
              anti_windup=True)
    pid.update(1.0, 0.0, 0.5)
    out = pid.update(1.0, 0.0, 0.5)
    assert out == pytest.approx(1.0)
