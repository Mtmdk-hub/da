# Система мониторинга ЛЭП на базе ROS 2 и Клевер 5

## 1. Клонирование репозитория
```bash
cd ~
git clone <URL_ВАШЕГО_РЕПОЗИТОРИЯ> nto_lep_inspection
cd ~/nto_lep_inspection
```

## 2. Настройка симулятора (карта ArUco 12×12 м и вторая фронтальная камера)
```bash
python3 scripts/setup_sim.py
```

## 3. Создание 3D-моделей ЛЭП и генерация случайного мира
```bash
python3 scripts/build_models.py
python3 scripts/generate_world.py
```
Эталонное описание сгенерированного мира сохраняется в `world_truth.json`.

## 4. Запуск симулятора, веб-интерфейса и миссии облёта
1. **Терминал 1 — запуск симулятора Gazebo:**
   ```bash
   source ~/clover2-dev/install/setup.bash
   ros2 launch clover2_sim gz_simple.launch.py
   ```
2. **Терминал 2 — запуск веб-приложения управления:**
   ```bash
   source ~/clover2-dev/install/setup.bash
   python3 ~/nto_lep_inspection/web/web_server.py
   ```
   Откройте в браузере `http://127.0.0.1:8085` и нажмите **«Старт»** (или запустите ноду вручную: `python3 ~/nto_lep_inspection/scripts/inspect_node.py`).
3. **Терминал 3 — просмотр топика `/insulators`:**
   ```bash
   source ~/clover2-dev/install/setup.bash
   ros2 topic echo /insulators
   ```
