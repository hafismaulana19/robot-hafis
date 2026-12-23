"""Simulasi respon kecepatan motor DC dengan kontroler PID.

Membandingkan PID tanpa anti-windup dan dengan anti-windup.

Model motor orde-1:  tau * dw/dt = -w + K * u
  w   : kecepatan motor (rad/s)
  u   : tegangan motor (V), dibatasi -12 V sampai 12 V
  K   : penguatan motor (rad/s per volt)
  tau : konstanta waktu motor (s)

Cara menjalankan dari folder utama repositori:
    pip install matplotlib
    python ros2_ws/src/robot_control/scripts/simulate_pid.py
"""

import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from robot_control.pid import PID  # noqa: E402

# Parameter motor dan simulasi
K, TAU = 10.0, 0.5           # rad/s/V, detik
V_MAX = 12.0                 # batas tegangan motor (V)
SETPOINT = 100.0             # kecepatan target (rad/s)
DT, T_END = 0.01, 6.0        # langkah waktu dan durasi simulasi (s)
KP, KI, KD = 0.2, 1.0, 0.0   # penguatan PID


def simulasi(anti_windup):
    pid = PID(KP, KI, KD, out_min=-V_MAX, out_max=V_MAX, anti_windup=anti_windup)
    w = 0.0
    waktu, kecepatan, tegangan = [], [], []
    for i in range(int(T_END / DT)):
        u = pid.update(SETPOINT, w, DT)
        w += DT * (K * u - w) / TAU
        waktu.append(i * DT)
        kecepatan.append(w)
        tegangan.append(u)
    return waktu, kecepatan, tegangan


def metrik(waktu, kecepatan):
    overshoot = (max(kecepatan) - SETPOINT) / SETPOINT * 100
    settling = None
    for i in range(len(kecepatan)):
        if all(abs(x - SETPOINT) <= 0.02 * SETPOINT for x in kecepatan[i:]):
            settling = waktu[i]
            break
    return overshoot, settling


def main():
    hasil = {
        "Tanpa anti-windup": simulasi(anti_windup=False),
        "Dengan anti-windup": simulasi(anti_windup=True),
    }

    print(f"Kp={KP}, Ki={KI}, Kd={KD}, setpoint={SETPOINT} rad/s, batas ±{V_MAX} V")
    for nama, (t, w, _) in hasil.items():
        os_, ts = metrik(t, w)
        print(f"{nama:20s}: overshoot = {os_:5.1f} %, settling time (2%) = {ts:.2f} s")

    try:
        import matplotlib.pyplot as plt
    except ImportError:
        print("matplotlib belum terpasang, grafik dilewati (pip install matplotlib)")
        return

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(9, 7), sharex=True)
    warna = {"Tanpa anti-windup": "#c0392b", "Dengan anti-windup": "#1e88e5"}
    for nama, (t, w, u) in hasil.items():
        ax1.plot(t, w, label=nama, color=warna[nama], lw=2)
        ax2.plot(t, u, label=nama, color=warna[nama], lw=2)
    ax1.axhline(SETPOINT, color="#555", ls="--", lw=1, label="Setpoint")
    ax1.set_ylabel("Kecepatan motor (rad/s)")
    ax1.set_title("Respon PID kecepatan motor: tanpa vs dengan anti-windup", weight="bold")
    ax1.legend()
    ax1.grid(True, color="#ddd")
    ax2.axhline(V_MAX, color="#555", ls=":", lw=1)
    ax2.set_ylabel("Tegangan motor (V)")
    ax2.set_xlabel("Waktu (s)")
    ax2.grid(True, color="#ddd")
    fig.tight_layout()

    keluaran = os.path.join(os.path.dirname(__file__), "..", "..", "..", "..",
                            "docs", "respon_anti_windup.png")
    fig.savefig(os.path.abspath(keluaran), dpi=150)
    print(f"Grafik disimpan di {os.path.abspath(keluaran)}")


if __name__ == "__main__":
    main()
