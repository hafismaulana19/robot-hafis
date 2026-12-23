"""Kontroler PID sederhana untuk kendali kecepatan motor robot.

Versi dasar: P, I, D, dan saturasi (pembatasan) output.
"""

import math


class PID:
    """Kontroler PID diskrit.

    Parameter
    ---------
    kp, ki, kd : float
        Konstanta proporsional, integral, dan derivatif.
    out_min, out_max : float
        Batas bawah dan atas output (misalnya tegangan motor -12 V sampai 12 V).
    """

    def __init__(self, kp, ki, kd, out_min=-math.inf, out_max=math.inf):
        if out_min >= out_max:
            raise ValueError("out_min harus lebih kecil dari out_max")
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.out_min = out_min
        self.out_max = out_max
        self.reset()

    def reset(self):
        """Mengosongkan memori integral dan error sebelumnya."""
        self.integral = 0.0
        self.prev_error = None

    def update(self, setpoint, measurement, dt):
        """Menghitung output PID untuk satu langkah waktu.

        setpoint    : nilai yang diinginkan (misalnya kecepatan target)
        measurement : nilai aktual hasil pembacaan sensor
        dt          : selang waktu sejak pemanggilan sebelumnya (detik)
        """
        if dt <= 0:
            raise ValueError("dt harus lebih besar dari 0")

        error = setpoint - measurement

        # Suku integral: akumulasi error terhadap waktu
        self.integral += error * dt

        # Suku derivatif: laju perubahan error (0 pada langkah pertama)
        if self.prev_error is None:
            derivative = 0.0
        else:
            derivative = (error - self.prev_error) / dt
        self.prev_error = error

        output = self.kp * error + self.ki * self.integral + self.kd * derivative

        # Saturasi: output dibatasi sesuai kemampuan aktuator
        return min(max(output, self.out_min), self.out_max)
