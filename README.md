# FacArena

Arena nhà máy (kho / dây chuyền / cell lắp ráp) trên **Isaac Sim 6.0 + ROS 2 Jazzy**.
Scenario khai báo bằng YAML, robot import từ folder description, pose bắt đầu đặt trong `robots.yaml`.

- Kế hoạch và roadmap: [docs/PLAN.md](docs/PLAN.md)
- Kết quả Phase 0 (spike): [docs/phase0-findings.md](docs/phase0-findings.md)
- Phase 1 (MVP): cách chạy, kết quả test, quirk của Isaac 6.0: [docs/phase1-notes.md](docs/phase1-notes.md)

## Yêu cầu

- Ubuntu 24.04, ROS 2 Jazzy (`/opt/ros/jazzy`)
- Isaac Sim `6.0.0.1` cài bằng pip vào một venv Python 3.12 (mặc định `~/env_isaac`, đổi bằng `ISAAC_PYTHON`)
- GPU NVIDIA RTX

## Cài đặt

```bash
# 1. Gói apt (ros2_control cho tay máy, simulation_interfaces cho reset/step)
sudo apt install -y ros-jazzy-simulation-interfaces ros-jazzy-ros2-control ros-jazzy-ros2-controllers

# 2. Source phụ thuộc chưa có bản apt cho Jazzy
vcs import src/external < fac_arena.repos

# 3. Build
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install

# 4. Mỗi terminal: Jazzy + workspace + ISAAC_PYTHON, RMW, ROS_DOMAIN_ID
source scripts/env.sh
```
Chưa cài bước 1 thì build tạm bằng `colcon build --symlink-install --packages-skip topic_based_ros2_control`.
Khi đó `scripts/env.sh` mượn `simulation_interfaces` đóng gói sẵn trong Isaac và in ra một dòng `note:`.

## Chạy

```bash
source scripts/env.sh
fac-arena list                                   # scenario và profile robot tìm thấy
fac-arena validate empty_hall                    # kiểm tra YAML, không mở Isaac
ros2 launch fac_arena_bringup arena.launch.py scenario:=empty_hall rviz:=true
ros2 launch fac_arena_bringup arena.launch.py robots:=my_robots.yaml gui:=true tf_mode:=prefixed rviz:=true
```

| Launch arg | Mặc định | Ý nghĩa |
|---|---|---|
| `scenario` | `empty_hall` | tên scenario, folder hoặc `scenario.yaml` |
| `robots` | `robots.yaml` cạnh scenario | danh sách robot và pose bắt đầu |
| `gui` | `false` | mở cửa sổ Isaac Sim |
| `rviz`, `rviz_robot` | `false`, robot đầu tiên | mở RViz. Ở chế độ `namespaced`, chọn robot cần xem |
| `tf_mode` | `namespaced` | `namespaced`: `/<robot>/tf`, frame không prefix (kiểu Nav2 multi-robot). `prefixed`: `/tf` chung, frame `<robot>/...` |
| `realtime` | `true` | `false` thì chạy nhanh nhất có thể |

Topic theo namespace `/<robot>/`:
- AMR: `cmd_vel`, `odom`, `scan`, `imu`.
- Tay máy: `joint_command`.
- Mọi robot: `joint_states`, `tf`, `tf_static`, `robot_description`.

Toàn cục có `/clock` và các service `simulation_interfaces` (`/reset_simulation`...). Ví dụ teleop, gửi lệnh cho tay máy, reset: xem [docs/phase1-notes.md](docs/phase1-notes.md#cách-chạy).

## Test

```bash
python3 -m pytest src/fac_arena_core/test src/fac_arena_sim/test   # unit, không cần Isaac
test/integration/run_empty_hall.sh /tmp/fac_arena_it               # launch thật, headless, khoảng 3 phút
```

## Cấu trúc

| Package | Chạy bằng | Vai trò |
|---|---|---|
| `fac_arena_core` | Python hệ thống | schema, loader, resolve description, compile ra `run_spec.json` |
| `fac_arena_sim` | `$ISAAC_PYTHON` | runner Isaac: dựng xưởng, import robot, graph ROS 2 |
| `fac_arena_robots` | – | profile robot (`profiles/*.yaml`) |
| `fac_arena_scenarios` | – | `scenarios/<tên>/{scenario.yaml, robots.yaml}` |
| `fac_arena_bringup` | – | launch, RViz, config controller |

`spikes/` là code thử nghiệm của Phase 0, không phải code chính thức. Cách chạy xem trong [docs/phase0-findings.md](docs/phase0-findings.md).
