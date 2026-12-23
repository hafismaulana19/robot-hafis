# robot-hafis

![CI](https://github.com/hafismaulana19/robot-hafis/actions/workflows/ci.yml/badge.svg)

Repositori latihan **Version Control dan CI/CD untuk Robotika** (Arsitektur Sistem Robot Cerdas, RET-502).
Repositori ini memakai struktur **monorepo**, yaitu seluruh lapisan sistem robot disimpan dalam satu repositori.

**Disusun oleh:** Hafis Maulana Saputra (4222411001), Robotika Malam A, Politeknik Negeri Batam

## Struktur Repositori

```
robot-hafis/
├── hardware/                 # skematik, BOM, wiring
├── firmware/                 # low level: ESP32/STM32
├── ros2_ws/src/
│   ├── robot_description/    # URDF/Xacro, mesh (Git LFS)
│   ├── robot_control/        # kontroler PID kecepatan motor
│   ├── robot_navigation/     # odometri, SLAM, Nav2
│   └── robot_perception/     # kamera, deteksi objek
├── docker/                   # lingkungan build reproducible
├── docs/                     # dokumentasi pendukung
├── .github/workflows/        # pipeline CI (GitHub Actions)
├── .gitignore                # berkas yang tidak masuk repositori
└── .gitattributes            # aturan teks/biner dan Git LFS
```

## Kontroler PID

Kontroler PID ada di `ros2_ws/src/robot_control/robot_control/pid.py`:

```
u(t) = Kp·e(t) + Ki·∫e(t)dt + Kd·de(t)/dt
```

dengan `e(t) = setpoint − measurement`. Output dibatasi (saturasi) antara `out_min` dan `out_max` sesuai kemampuan aktuator, dan dilengkapi **anti-windup** pada integrator.

```python
from robot_control.pid import PID

pid = PID(kp=1.2, ki=0.4, kd=0.01, out_min=-12.0, out_max=12.0)
tegangan = pid.update(setpoint=100.0, measurement=80.0, dt=0.01)
```

## Anti-Windup

Saat motor diminta berakselerasi jauh, output PID tertahan di batas tegangan (misalnya 12 V). Pada PID biasa, suku integral **terus menumpuk** selama saturasi (*integral windup*), sehingga ketika kecepatan sudah mencapai target, integral yang terlanjur besar membuat motor **melewati target (overshoot)** dan lama kembali stabil.

Fitur **anti-windup (clamping)** menghentikan penumpukan integral saat output sudah mentok di batas dan error masih mendorong ke arah batas yang sama. Fitur ini aktif secara bawaan (`anti_windup=True`).

```python
pid = PID(kp=0.2, ki=1.0, kd=0.0, out_min=-12.0, out_max=12.0, anti_windup=True)
```

### Hasil simulasi

Simulasi motor DC orde-1 (K = 10 rad/s/V, τ = 0,5 s), setpoint 100 rad/s, batas tegangan ±12 V, Kp = 0,2, Ki = 1,0:

| Kondisi | Overshoot | Settling time (2%) |
|---|---|---|
| Tanpa anti-windup | 18,5 % | 2,73 s |
| Dengan anti-windup | 2,0 % | 1,21 s |

![Respon anti-windup](docs/respon_anti_windup.png)

Menjalankan simulasi sendiri:

```bash
pip install matplotlib
python ros2_ws/src/robot_control/scripts/simulate_pid.py
```

## Menjalankan Unit Test

```bash
pip install pytest
pytest ros2_ws/src/robot_control/test -v
```

Unit test yang sama dijalankan otomatis oleh **GitHub Actions** setiap ada push atau Pull Request ke `main`.

## Format Commit

Repositori ini memakai **Conventional Commits**: `tipe(lingkup): deskripsi`

| Tipe | Kegunaan |
|---|---|
| `feat` | Fitur baru |
| `fix` | Perbaikan bug |
| `test` | Menambah atau memperbaiki pengujian |
| `docs` | Perubahan dokumentasi |
| `ci` | Perubahan pipeline CI |
| `chore` | Pekerjaan pendukung (struktur, konfigurasi) |
