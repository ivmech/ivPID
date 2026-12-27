# ivPID

[English](README.md) | **Türkçe**

Python için basit bir PID kontrolcü: tek dosya, bağımlılığı yok.

![PID kontrolcü şeması](docs/images/pid_control.png)

## Kurulum

```bash
pip install git+https://github.com/ivmech/ivPID
```

Ya da [`PID.py`](PID.py) dosyasını projenize kopyalayın.

## Kullanım

```python
import time
from PID import PID

pid = PID(P=8, I=0.05, D=0)
pid.SetPoint = 60              # hedef
pid.setOutputLimits(0, 100)    # örneğin % olarak PWM doluluk oranı
pid.setWindup(2000)            # biriken hatanın sınırı

while True:
    pid.update(sicaklik_oku())       # sizin sensörünüz
    isitici_gucu(pid.output)         # sizin sürücünüz
    time.sleep(1)
```

| | |
|---|---|
| `PID(P, I, D)` | Kontrolcüyü katsayılarıyla oluşturur |
| `SetPoint` | Hedef değer |
| `update(feedback_value)` | Yeni ölçümü alır, `output` değerini hesaplar |
| `output` | Sonuç |
| `setKp`, `setKi`, `setKd` | Katsayıları çalışırken değiştirir |
| `setSampleTime(saniye)` | İki hesap arasındaki en kısa süre |
| `setWindup(sınır)` | Biriken hatayı sınırlar (varsayılan 20); çıkışın integral kısmı `Ki * sınır` içinde kalır |
| `setOutputLimits(min, max)` | Çıkışı sınırlar (varsayılan kapalı) |
| `setDerivativeOnMeasurement()` | `SetPoint` değişince çıkış sıçramaz (varsayılan kapalı) |
| `clear()` | Hesabı sıfırlar; katsayılar, `SetPoint` ve ayarlar kalır |

Simülasyonda kendi saatinizi saniye olarak verin: `PID(..., current_time=0)` ve `update(deger, current_time=t)`.

## Örnekler

- [`examples/heater_simulation.py`](examples/heater_simulation.py): simüle edilmiş ısıtıcı, donanım gerekmez
- [`examples/rpi_heater.py`](examples/rpi_heater.py): DS18B20 sensör ve SSR ile Raspberry Pi (henüz gerçek donanımda denenmedi)
- [`test_pid.py`](test_pid.py) ve [notebook](Implementing%20PID%20in%20Python.ipynb): grafikli basamak cevabı

![Hedef sıcaklığı takip eden simüle ısıtıcı](docs/images/heater.png)

## Testler

```bash
python -m unittest discover tests
```

## Diğer

- Yapay zeka kodlama asistanları için notlar: [AGENTS.md](AGENTS.md) (İngilizce)
- Dokümantasyon: https://ivmech.github.io/ivPID (İngilizce)
- PID kontrolcüler hakkında: https://en.wikipedia.org/wiki/PID_controller (İngilizce)

## Lisans

GPL-3.0-or-later, bkz. [LICENSE](LICENSE).
