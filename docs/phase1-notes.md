# Phase 1: MVP, ghi chú và kết quả

Xong ngày 2026-12-23, chờ duyệt. Đo trên RTX 3070 Ti 8 GB, Isaac Sim 6.0.0.1 (pip, `~/env_isaac`), ROS 2 Jazzy.

## Tiêu chí "Xong khi" (docs/PLAN.md)

| Tiêu chí | Trạng thái | Kiểm chứng bằng |
|---|---|---|
| Launch lên đủ 3 robot đúng pose trong YAML, sửa YAML thì pose đổi theo | Đạt | `spawn_pose_from_yaml`: đo bằng scan tới tường nam, 3.0 m ở pose mặc định và 4.0 m sau khi dời `amr_1` sang (5, 4) |
| Teleop được `amr_1` | Đạt | `cmd_vel` tiến 1.0 m, ngang −0.6 m, quay 1.0 rad, khớp lệnh |
| Tay máy làm theo `joint_command` | Đạt | `joint_1` → 0.5 rad, `joint_2` → −0.3 rad, sai số < 0.05 |
| RViz hiển thị TF và scan của từng namespace | Đạt phần tự động | Chuỗi TF `odom→front_laser`, `odom→front_left_wheel_link`, `world→jaw_tip` resolve được. Mesh của mọi robot resolve được. Phần hình ảnh **cần bạn xem**, lệnh ở dưới |
| YAML sai bị báo lỗi trước khi Isaac khởi động | Đạt | Báo lỗi trong 0.4 s, exit 1, không có process Isaac nào được bật. Mọi lỗi được liệt kê cùng lúc |

Ngoài tiêu chí:
- `ResetSimulation` đưa robot về đúng spawn, sai số 0.0 mm / 0.002°. Tay máy về 0, và drive vẫn chạy sau reset.
- Ctrl+C dừng toàn bộ trong khoảng 1 s.

## Cách chạy

```bash
source scripts/env.sh

# Kiểm tra file mà không cần mở Isaac
fac-arena validate empty_hall --robots my_robots.yaml

# Headless, RViz xem amr_1
ros2 launch fac_arena_bringup arena.launch.py scenario:=empty_hall rviz:=true

# Mở cửa sổ Isaac Sim, một RViz cho tất cả robot (frame <robot>/...)
ros2 launch fac_arena_bringup arena.launch.py gui:=true rviz:=true tf_mode:=prefixed

# Đổi bộ robot và pose
ros2 launch fac_arena_bringup arena.launch.py robots:=/path/to/my_robots.yaml

# Teleop amr_1 (terminal khác, cũng source scripts/env.sh)
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/amr_1/cmd_vel

# Lệnh cho tay máy
ros2 topic pub --once /arm_1/joint_command sensor_msgs/msg/JointState "{name: [joint_1, joint_2], position: [0.5, -0.3]}"

# Reset
ros2 service call /reset_simulation simulation_interfaces/srv/ResetSimulation "{}"

# Mở RViz cho run mới nhất, xem robot khác
ros2 launch fac_arena_bringup rviz.launch.py robot:=amr_2
```

Mỗi lần launch ghi `runs/<id>/run_spec.json`, kèm URDF đã resolve và config RViz.

## Kết quả test

- **Unit:** 40 passed, chạy bằng `python3 -m pytest src/fac_arena_core/test src/fac_arena_sim/test`. Gồm schema, compile, resolver trên các description thật, validation pose, config RViz, transform, toán IMU, toán kinematic drive và lịch publish.
- **Integration:** chạy bằng `test/integration/run_empty_hall.sh [log_dir]`, khoảng 3 phút, dùng `ROS_DOMAIN_ID=42`. Gồm 5 test: YAML sai, full check trên `robots.yaml` mặc định, dời spawn, và 2 lần Ctrl+C. Checker là `test/integration/check_empty_hall.py`.

| Số liệu (realtime, headless) | Giá trị |
|---|---|
| Isaac khởi động tới lúc rclpy sẵn sàng | khoảng 20 s |
| Dựng xưởng + 3 robot (USD đã cache) tới READY | 1.6 s |
| `/clock` | 60 Hz |
| `odom` | 50 Hz |
| `scan` | 10 Hz, 270 tia, 0 tia chạm chính robot |
| `imu`, `joint_states` | 60 Hz |
| IMU lúc đứng yên | [0, 0, 9.81] |

Topic publish sau mỗi frame. Vì vậy tần số tối đa bằng frame rate, tức 60 Hz ở chế độ realtime. Sensor khai báo hz cao hơn sẽ bị giới hạn ở mức đó.

## Phát hiện khi làm Phase 1

Đây là các quirk của Isaac 6.0, đã xử lý trong code:

1. **IMUSensor (experimental) bị segfault ở physics step đầu tiên** nếu cùng articulation có RaycastSensor. Hai sensor đặt trên hai robot khác nhau thì không sao. Cách xử lý: runner tự tính IMU từ trạng thái link qua tensor API ở mỗi physics step. Orientation và angular velocity lấy trực tiếp, linear acceleration lấy bằng sai phân vận tốc rồi trừ trọng lực. IMU này là IMU lý tưởng, không có nhiễu.
2. **Sàn dạng box mỏng, kích thước lớn làm tiếp xúc bánh xe sai** tuỳ theo hướng robot: robot ở yaw 0 nảy, lún hoặc nghiêng. Cách xử lý: collider sàn là `UsdGeom.Plane` vô hạn tại z = 0, còn tấm sàn chỉ để hiển thị. Sau khi sửa, robot đứng yên ổn định (z = 0.026, roll và pitch bằng 0).
3. **`depths` của RaycastSensor luôn trả về `min_range`.** Cách xử lý: range = |`hit_positions`| trong frame sensor. Tia trượt (miss) cho `hit_position` (0, 0, 0) và prim rỗng.
4. **Lidar ridgeback nằm trong convex hull của thân xe.** Mesh thân có tiết diện hình thoi, còn lidar nằm ngoài mesh thật nhưng trong hull, nên 175/270 tia chạm chính robot. Cách xử lý: "self filter" lúc khởi động.
   - Dò những tia chạm chính robot, cả khi robot đang hạ mấy mm cuối xuống sàn.
   - Bắn ngược từ ngoài vào để tìm điểm ra khỏi thân, rồi dời gốc tia ra ngoài 0.06–0.55 m.
   - Khởi động lại timeline một lần để sensor đọc gốc tia mới.
   - Tắt được bằng `self_filter: false` trong profile.
5. **Runner treo khi `ros2 launch` bị SIGKILL.** Stdout lúc đó là pipe tới process đã chết, nên `log()` trong signal handler ném `BrokenPipeError` trước khi kịp đặt cờ STOP. Exception này xảy ra trong callback của Kit nên bị nuốt mất.
   - Cách xử lý: đặt STOP trước, và `log()` không bao giờ ném exception.
   - Runner cũng tự dừng khi process cha mất. Đo được: tự thoát sau 0.76 s, SIGTERM thoát sau 0.76 s.
   - Lúc READY, nếu có `/clock` khác trên cùng `ROS_DOMAIN_ID` thì runner cảnh báo. Đây chính là thứ đã làm hỏng một lần test: `robot_state_publisher` báo "Moved backwards in time" liên tục.
6. **`ros2 launch` chạy nền từ script không nhận SIGINT.** Bash không bật job control sẽ cho process nền ignore SIGINT. Script test dùng `set -m` và gửi SIGINT tới cả process group, giống Ctrl+C.
7. **Reset hoạt động với runner Phase 1** (gồm self filter, IMU tự tính, lịch publish theo sim time). `/clock` quay về 0 sau reset, giống kết quả Phase 0. Cách xử lý cho referee và agent sẽ quyết định ở Phase 3.

## Hạn chế, để phase sau

- **Chưa cài gói apt** `ros-jazzy-simulation-interfaces ros-jazzy-ros2-control ros-jazzy-ros2-controllers`, vì cần sudo. Trong lúc chờ, `scripts/env.sh` tự mượn `simulation_interfaces` đóng gói sẵn trong Isaac và in ra một dòng `note:`. Nên cài bằng một terminal thật: `sudo apt update && sudo apt install -y ...`.
- Tay máy nhận lệnh thẳng qua `joint_command`. Phần `topic_based_ros2_control` + JointTrajectoryController (cho MoveIt) làm ở Phase 2 và cần gói apt ở trên.
- IMU là IMU lý tưởng. Fault/noise injection nằm trong backlog.
- Nếu `ros2 launch` bị `kill -9`, runner tự thoát, nhưng các `robot_state_publisher` (C++) vẫn sống. Đây là hành vi chung của ROS 2 launch. Ctrl+C và SIGTERM thì dừng sạch.
- Chưa đo hiệu năng với 8 robot ở runner chính thức (Phase 2 làm, mục tiêu RTF ≥ 0.8).
