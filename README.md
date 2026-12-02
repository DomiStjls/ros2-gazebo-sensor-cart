# Каретка с поворотным датчиком в ROS 2 и Gazebo

Каретка подъезжает к точке осмотра, останавливается и поворачивает датчик. Узел использует `ros2_control` и отдельно проверяет по измерениям, что основание остановилось до поворота. При потере потока позы узел отменяет активную цель. Это портфолио-версия проекта курса ШАД по ROS 2.

[Запись 41 секунды](demo/sensor-cart.mp4) · [Результаты прогонов](evidence/RESULTS.md)

## Запуск

Среда исходных прогонов — Ubuntu 24.04, ROS 2 Jazzy и Gazebo Harmonic. Понадобятся ROS 2, `rosdep` (инициализированный на компьютере) и `colcon`.

Из корня репозитория:

```bash
source /opt/ros/jazzy/setup.bash
rosdep update
rosdep install --from-paths src --ignore-src --rosdistro jazzy -y
colcon build
source install/setup.bash
ros2 launch cart_sim sim.launch.py gui:=false
```

Во втором терминале из того же каталога:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 run cart_sim check_mission.py --base 0.20 --arm -0.40 --output /tmp/cart-mission.json
```

Сцену нужно перезапустить между прогонами. Для сценария с потерей позы на свежей сцене:

```bash
timeout --kill-after=5s 120s ros2 run cart_sim check_mission_fault.py \
  --base 0.70 --arm -1.05 --output /tmp/cart-fault.json
```

Модель, датчик и кинематика находятся в `cart_description`. Сцена, контроллеры, координатор миссии и проверки — в `cart_sim`. Числа в `evidence` относятся к исходным прогонам.

## Происхождение

Учебный проект Дарьи Шевченко. Уведомление о лицензии исходного учебного комплекта сохранено в `NOTICE-course.txt`. Пакеты ROS содержат свою декларацию лицензии в `package.xml`.
