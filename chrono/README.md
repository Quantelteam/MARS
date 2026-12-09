# Проверка в Project Chrono (PyChrono)

`rover_chrono.py` повторяет опыты браузерного симулятора в Project Chrono — открытом физическом движке, на котором моделируют роверы NASA (Curiosity, VIPER). Грунт моделируется модулем **SCM** (Bekker–Wong + Janosi–Hanamoto) с теми же параметрами, что и в браузере.

Ровер — **Papaya Pathfinder Mini** (github.com/tronxi/papaya-pathfinder, Apache-2.0). Размеры сняты с CAD: шина Ø54 × 25 мм, оси через 80 и 60 мм, колея ≈ 175 мм, шарниры рокера и тележки на 40 мм выше оси колеса. **Масса (0,45 кг) и обороты (150 об/мин) — оценки**: впишите измеренные значения в `ROVER` в начале скрипта или передайте `--mass` и `--rpm`.

## Установка (Arch Linux, ноутбук без NVIDIA — подходит)

```bash
curl -L -O https://github.com/conda-forge/miniforge/releases/latest/download/Miniforge3-Linux-x86_64.sh
bash Miniforge3-Linux-x86_64.sh          # на всё "yes", потом перезапустить терминал
conda create -n chrono python=3.12 -y    # PyChrono 10 собран под Python 3.12
conda activate chrono
conda install -c projectchrono -c conda-forge "projectchrono::pychrono" matplotlib -y
python -c "import pychrono.vehicle, pychrono.irrlicht; print('ok')"
```

Важно: нужна сборка именно с канала **projectchrono**. В пакете `pychrono` с conda-forge нет модулей `vehicle` (грунт SCM) и `irrlicht` (3D-окно).

## Запуск

```bash
python rover_chrono.py                                         # Марс, M90, 10°, 3D-окно
python rover_chrono.py --planet moon --soil lunar --angle 8
python rover_chrono.py --sweep 0 24 2 --novis                  # серия углов → максимальный угол
python rover_chrono.py --angle 10 --frames                     # кадры → видео
ffmpeg -framerate 60 -i frames/%05d.png -pix_fmt yuv420p rover.mp4
python rover_chrono.py --tire mesh --stl tire.stl              # настоящая шина с грунтозацепами (медленнее)
```

| Ключ | Что делает |
|---|---|
| `--planet earth/mars/moon` | g = 9,81 / 3,71 / 1,62 м/с² |
| `--soil m90/lunar/sand/loose` | грунт (источники — в скрипте, словарь `SOILS`) |
| `--angle` | угол склона, ° |
| `--sweep ОТ ДО ШАГ` | серия углов без окна |
| `--k-scale similar/paper` | модуль сдвига K: уменьшенный по подобию колеса (как в браузере) или как в статье |
| `--mass`, `--rpm` | ваши измерения |
| `--dt`, `--grid` | шаг по времени и сетка грунта (меньше — точнее, но дольше) |

## Что получается

- `results/run_<планета>_<грунт>_<угол>deg.csv` — 100 строк в секунду: путь, скорость, буксование; для каждого колеса нагрузка `N_`, погружение `z_` и буксование `s_`; тангаж.
- `results/run_plot.png` — путь, буксование и погружение от времени.
- `results/sweep_<планета>_<грунт>.csv` и `sweep_plot.png` — серия углов: доехал или нет, среднее буксование, максимальное погружение.

## Сравнение с браузерным симулятором

1. В браузере выбрать ту же планету и грунт, вписать ту же массу и обороты.
2. В «Лаборатории» запустить автосерию по углу с тем же шагом.
3. Свести в таблицу: угол, буксование (браузер / Chrono), доехал или нет, максимальный угол.

## Честные оговорки

- Оба симулятора — моделирование, не эксперимент. Параметры грунтов взяты из лабораторных измерений на симулянтах.
- Модуль сдвига K в статьях измерен для больших колёс. При K «как в статье» маленький ровер почти не может ехать — это известная проблема масштаба модели Беккера. По умолчанию K уменьшен по подобию (r / 0,25 м); это допущение, его можно проверить опытом на песке.
- В Chrono дифференциал сделан так же, как в браузере (качающаяся балка + тяги), а не точной копией механизма Papaya — по кинематике они равносильны.
