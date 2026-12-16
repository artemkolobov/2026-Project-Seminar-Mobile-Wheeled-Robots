# Практическая работа 5, вариант 06

## Сборка

```bash
cd ~/practices_ws
colcon build --symlink-install --packages-select digits_slam
source install/setup.zsh
```

## Эксперименты

```bash
ros2 launch digits_slam slam_experiment.launch.py slam_config:=default encoder_noise:=0.0   # 1
ros2 launch digits_slam slam_experiment.launch.py slam_config:=default encoder_noise:=0.02  # 2
ros2 launch digits_slam slam_experiment.launch.py slam_config:=default encoder_noise:=0.1   # 3
ros2 launch digits_slam slam_experiment.launch.py slam_config:=tuned encoder_noise:=0.0     # 4
```

Все 4 подряд: `bash ~/practices_ws/src/practice-05/digits_slam/scripts/run_all_experiments.sh use_rviz:=false`.

Launch запускает Webots, робота, GT-супервизор, `/cmd_vel` (0.2 м/с, 0.09 рад/с), `slam_toolbox`, RViz и запись bag;
останавливается сам после 4 кругов. Записи: `digits_slam/bags/<slam_config>_noise_<encoder_noise>`.
Прочие аргументы: `ros2 launch digits_slam slam_experiment.launch.py --show-args`.

Эталонная карта: `python3 digits_slam/scripts/generate_map.py` → `digits_slam/maps/digits_06_reference.*` (0.05 м).

## Параметры slam_toolbox

Основа — `mapper_params_online_async.yaml` (slam_toolbox 2.8.5).

Стандартная (`config/slam_default.yaml`), только совместимость:

| Параметр | Было | Стало |
|---|---|---|
| `scan_topic` | `/scan` | `/scan_ccw` (скан Webots с отрицательным шагом угла разворачивает узел `scan_reverser`) |
| `max_laser_range` | 20.0 | 3.5 |

Подобранная (`config/slam_tuned.yaml`) = стандартная +:

| Параметр | Было | Стало |
|---|---|---|
| `minimum_travel_distance` | 0.5 | 0.1 |
| `minimum_travel_heading` | 0.5 | 0.1 |
| `scan_buffer_size` | 10 | 20 |
| `link_scan_maximum_distance` | 1.5 | 2.5 |
| `occupancy_threshold` | 0.1 | 0.25 |
| `min_pass_through` | 2 | 3 |

## Записываемые данные

| Топик | Для чего |
|---|---|
| `/tf` | GT `world -> base_link_gt`, SLAM `map -> odom`, одометрия `odom -> base_link` |
| `/tf_static` | `world -> map` (стартовая поза) |
| `/odom` | колёсная одометрия |
| `/map` | карты SLAM |

## Анализ

```bash
pip install --user --break-system-packages nbconvert nbformat ipykernel "matplotlib-inline==0.1.6"
python3 -m ipykernel install --user
cd ~/practices_ws/src/practice-05/analysis
python3 -m nbconvert --to notebook --execute --inplace slam_analysis.ipynb
```

Результаты и анализ — в `analysis/slam_analysis.ipynb`, рисунки — в `analysis/figures/`.
