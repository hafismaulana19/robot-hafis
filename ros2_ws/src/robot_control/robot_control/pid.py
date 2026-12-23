"""Kontroler PID sederhana untuk kendali kecepatan motor robot.

Fitur: P, I, D, saturasi output, dan anti-windup (clamping) pada integrator.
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
    anti_windup : bool
        Jika True, integrator berhenti menumpuk error saat output sudah
        tersaturasi ke arah yang sama dengan error (metode clamping).
    """

    def __init__(self, kp, ki, kd, out_min=-math.inf, out_max=math.inf,
                 anti_windup=True):
        if out_min >= out_max:
            raise ValueError("out_min harus lebih kecil dari out_max")
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.out_min = out_min
        self.out_max = out_max
        self.anti_windup = anti_windup
        self.reset()

    def reset(self):
        """Mengosongkan memori integral dan error sebelumnya."""
        self.integral = 0.0
        self.prev_error = None

    def _clamp(self, value):
        return min(max(value, self.out_min), self.out_max)

    def update(self, setpoint, measurement, dt):
        """Menghitung output PID untuk satu langkah waktu.

        setpoint    : nilai yang diinginkan (misalnya kecepatan target)
        measurement : nilai aktual hasil pembacaan sensor
        dt          : selang waktu sejak pemanggilan sebelumnya (detik)
        """
        if dt <= 0:
            raise ValueError("dt harus lebih besar dari 0")

        error = setpoint - measurement

        # Suku derivatif: laju perubahan error (0 pada langkah pertama)
        if self.prev_error is None:
            derivative = 0.0
        else:
            derivative = (error - self.prev_error) / dt
        self.prev_error = error

        # Calon nilai integral jika error ikut diakumulasi
        integral_baru = self.integral + error * dt
        output_mentah = (self.kp * error + self.ki * integral_baru
                         + self.kd * derivative)

        # Anti-windup (clamping): bila output sudah mentok di batas dan error
        # masih mendorong ke arah batas yang sama, integral tidak boleh terus
        # menumpuk. Integral hanya diisi sampai nilai yang tepat membuat
        # output menyentuh batas, dan tidak pernah dibuat lebih kecil.
        mentok_atas = output_mentah > self.out_max and error > 0
        mentok_bawah = output_mentah < self.out_min and error < 0
        if self.anti_windup and self.ki != 0 and (mentok_atas or mentok_bawah):
            batas = self.out_max if mentok_atas else self.out_min
            integral_pas = (batas - self.kp * error
                            - self.kd * derivative) / self.ki
            if mentok_atas:
                self.integral = max(self.integral, min(integral_baru, integral_pas))
            else:
                self.integral = min(self.integral, max(integral_baru, integral_pas))
            output_mentah = (self.kp * error + self.ki * self.integral
                             + self.kd * derivative)
        else:
            self.integral = integral_baru

        # Saturasi: output dibatasi sesuai kemampuan aktuator
        return self._clamp(output_mentah)
