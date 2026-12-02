# Практическая работа 4, вариант 06

## Сборка

```bash
cd ~/practices_ws
colcon build --symlink-install --packages-select digits_localization
source install/setup.zsh
```

## Запуск экспериментов

```bash
ros2 launch digits_localization localization.launch.py localization_mode:=initial init_error:=small particles:=small
ros2 launch digits_localization localization.launch.py localization_mode:=initial init_error:=small particles:=large
ros2 launch digits_localization localization.launch.py localization_mode:=initial init_error:=large particles:=small
ros2 launch digits_localization localization.launch.py localization_mode:=initial init_error:=large particles:=large
ros2 launch digits_localization localization.launch.py localization_mode:=global particles:=small
ros2 launch digits_localization localization.launch.py localization_mode:=global particles:=large
```

Дополнительные параметры: `duration` (150 с), `position_threshold`, `yaw_threshold`, `confirm_time`, `results_dir`, `use_rviz`.

## Выбранные значения

- Частицы: `small` — 200..1000, `large` — 2000..15000.
- Ошибка догадки (Δx, Δy, Δyaw) относительно старта (2, 0, π/2): малая — (0.15 м, −0.10 м, 0.25 рад), большая — (0.50 м, −0.45 м, 1.0 рад).
- Пороги: 0.15 м и 0.1 рад, подтверждение 20 с, длительность эксперимента 150 с.

## Результаты

| # | Инициализация | Частицы | Время сходимости, с |
|---|---|---|---|
| 1 | малая ошибка | 200..1000 | 5.02 |
| 2 | малая ошибка | 2000..15000 | 5.06 |
| 3 | большая ошибка | 200..1000 | нет |
| 4 | большая ошибка | 2000..15000 | 15.55 |
| 5 | глобальная | 200..1000 | 11.42 |
| 6 | глобальная | 2000..15000 | 61.73 |

![](results/convergence_times.png)
![](results/initial_smallerr_smallparticles.png)
![](results/initial_smallerr_largeparticles.png)
![](results/initial_largeerr_smallparticles.png)
![](results/initial_largeerr_largeparticles.png)
![](results/global_smallparticles.png)
![](results/global_largeparticles.png)

## Анализ

При малой ошибке догадки сходимость быстрая и почти не зависит от числа частиц. При большой ошибке и глобальной инициализации из-за симметрии сцены фильтр может застрять на ложной позе (повёрнутой на 90 или 180 градусов). Большое число частиц помогает выйти к правильной позе, с малым результат нестабилен (эксперимент 3 не сошёлся). После сходимости ошибка во всех случаях примерно 2–3 см и 0.01 рад.
