# Детектор ладони Unitree G1

Система определяет центр протянутой ладони по RGB и глубине со встроенной Intel RealSense D435i. Захват, распознавание и расчёт координат выполняются на борту G1 EDU Plus. Результат — `xyz_m` в метрах относительно `base_link` (`pelvis` в проверенной URDF). Оси базы направлены вперёд, влево и вверх. Детектор только читает телеметрию и не отправляет команды движения.

## Стек

| Компонент | Проверенная версия |
| --- | --- |
| Борт | Ubuntu 20.04.6 LTS, ARM64, glibc 2.31 |
| Захват RGB-D | Intel RealSense D435i, librealsense 2.50.0, C++14, GCC 9.4.0 |
| Детектор | Python 3.12.16, MediaPipe 1.2.3, Hand Landmarker float16 v1 |
| Обработка кадров | OpenCV contrib 4.11.0.86, NumPy 1.26.4 |
| Телеметрия | Системный Python 3.8.10, Cyclone DDS 0.10.5, Unitree SDK2 Python `814556d15970dd2ecf1c9984e845ca02ab07e206` |

Полный список Python-пакетов — в [requirements-g1.txt](requirements-g1.txt). Захват работает напрямую через librealsense 2.50.0. На проверенном G1 библиотека поставлялась в пакете `ros-noetic-librealsense2` и находилась в `/opt/ros/noetic`. Запуск ROS 1 для работы детектора не требуется.

## Принцип работы

1. `capture.cpp` захватывает синхронные RGB и глубину 640×480 при 30 кадрах/с. В детектор поступает около 5 пар кадров в секунду.
2. MediaPipe находит опорные точки кисти. По запястью и основаниям пальцев вычисляется центр ладони `pixel: [u, v]` на цветном кадре. По согласованным отсчётам глубины вокруг центра восстанавливается 3D-точка.
3. `g1_geometry.py` преобразует точку из системы камеры в систему базы по URDF, калибровке RGB и глубины и углам пояса из DDS-топика `rt/lf/lowstate`.
4. `live_palm.py` выдаёт координаты одной открытой ладони внутри заданной зоны. Кадры старше 350 мс отбрасываются. Поле `age_ms` показывает возраст измерения при выдаче.

## Развёртывание на G1

Все команды выполняются в оболочке **на борту G1**. Для первичной установки нужен доступ к GitHub, PyPI и хранилищу модели MediaPipe.

### 1. Проверить камеру и штатные зависимости

```bash
lsusb -d 8086:0b3a
g++ -dumpfullversion
dpkg-query -W ros-noetic-librealsense2
git -C ~/unitree_sdk2_python rev-parse HEAD
/usr/bin/python3 -c 'from importlib.metadata import version; print(version("cyclonedds"))'
test -r ~/g1_29dof_rev_1_0_with_inspire_hand_FTP.urdf
```

На проверенном G1 установлен `ros-noetic-librealsense2=2.50.0-1focal.20211115.135230`. Используйте URDF для аппаратной ревизии вашего робота.

### 2. Установить детектор и собрать захват

```bash
G1_DIR=$(mktemp -d "$HOME/g1-palm.XXXXXX") && (
  set -euo pipefail
  cd "$G1_DIR"
  git clone https://github.com/Gor513/g1_palm_detector.git app

  archive='cpython-3.12.16+20261026-aarch64-unknown-linux-gnu-install_only_stripped.tar.gz'
  curl --http1.1 -fL --retry 3 --retry-all-errors \
    "https://github.com/astral-sh/python-build-standalone/releases/download/20261026/$archive" \
    -o "$archive"
  printf '%s  %s\n' \
    bb4b6392670c5d3f93876996fcaa19858a4a413a0c7720144c18b0d6f1f0db2d "$archive" |
    sha256sum -c -
  tar -xzf "$archive"

  ./python/bin/python3.12 -m pip install --only-binary=:all: \
    --target ./site -r app/requirements-g1.txt
  bash app/fetch-model.sh ./models
  bash app/build-g1-capture.sh
  timeout 8s ./app/capture_diagnostics --list
  printf 'Скрипт запуска на G1: %s\n' "$G1_DIR/app/collect_acceptance.sh"
)
```

Исходники, Python, модель и пакеты размещаются в `G1_DIR`. Системное окружение G1 остаётся отдельным.

### 3. Проверить глубину и запустить распознавание

Зафиксируйте G1, завершите телеоперацию и убедитесь, что штатное видео с головы работает. Для временной остановки и восстановления `video_hub_pc4` оператору нужен доступ к `sudo`. После завершения проверьте штатное изображение.

```bash
bash "$G1_DIR/app/collect_acceptance.sh" --probe
bash "$G1_DIR/app/collect_acceptance.sh" --live
```

`--probe` выводит число валидных точек глубины. `--live` печатает JSONL до `Ctrl+C`. Для одного измерения используйте `--once`.

### Запуск онлайн-детектора по SSH

Выполните с сервера, у которого есть сетевой доступ к G1. Укажите SSH-адрес робота и абсолютный путь к скрипту на борту из вывода шага 2.

```bash
G1=unitree@g1-hostname
G1_SCRIPT=/home/unitree/g1-palm.XXXXXX/app/collect_acceptance.sh
printf -v remote_command 'bash %q --live' "$G1_SCRIPT"
ssh -t -o StrictHostKeyChecking=yes -o ConnectTimeout=5 "$G1" "$remote_command"
```

`G1_DIR` задаётся в оболочке на роботе в ходе установки. В новой сессии укажите сохранённый абсолютный путь.

Детектор работает на борту G1, а сервер получает строки JSONL с координатами и статусами. `-t` нужен для интерактивного подтверждения запуска. Для завершения нажмите `Ctrl+C` и проверьте восстановление штатного видео.

