# Changelog

Semua perubahan penting pada repositori ini dicatat di berkas ini.
Format mengikuti [Keep a Changelog](https://keepachangelog.com/id/1.1.0/) dan penomoran versi mengikuti [Semantic Versioning](https://semver.org/lang/id/).

## [0.1.0] - 2026-12-23

### Ditambahkan
- Struktur monorepo robot: `hardware/`, `firmware/`, `ros2_ws/src/`, `docker/`, `docs/`, dan `.github/workflows/`.
- `.gitignore` untuk hasil build ROS 2, rosbag, dan berkas editor.
- `.gitattributes` untuk normalisasi akhir baris dan berkas biner (Git LFS).
- Kontroler PID kecepatan motor dengan saturasi output (`robot_control/pid.py`).
- Anti-windup (clamping) pada integrator PID.
- Unit test PID dengan pytest (11 test).
- Simulasi respon motor untuk membandingkan PID tanpa dan dengan anti-windup.
- Pipeline CI GitHub Actions yang menjalankan unit test pada setiap push dan Pull Request ke `main`.
