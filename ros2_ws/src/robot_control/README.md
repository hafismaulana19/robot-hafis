# robot_control

Kontroler **PID** kecepatan motor (Python) dengan saturasi output dan anti-windup.

| Berkas | Isi |
|---|---|
| `robot_control/pid.py` | Kelas `PID` |
| `test/test_pid.py` | Unit test (pytest), termasuk anti-windup |
| `scripts/simulate_pid.py` | Simulasi motor: tanpa vs dengan anti-windup |

Menjalankan unit test dari folder utama repositori:

```bash
pip install pytest
pytest ros2_ws/src/robot_control/test -v
```
