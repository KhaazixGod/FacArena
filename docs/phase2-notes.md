# Phase 2: nội dung nhà máy và scale lên 8 robot, ghi chú và kết quả

Đang làm. Phần 1 đã commit ở `64070b6`, việc nhân 3 kích thước xưởng chưa commit. Phần cần gói apt (ros2_control chạy thật, ví dụ MoveIt và Nav2) còn chờ cài gói.
Đo trên RTX 3070 Ti 8 GB, Isaac Sim 6.0.0.1 (pip, `~/env_isaac`), ROS 2 Jazzy.

## Trạng thái theo plan (docs/PLAN.md)

| Hạng mục | Trạng thái | Kiểm chứng bằng |
|---|---|---|
| Builtin parametric: `box`, `pallet`, `rack`, `table`, `workbench`, `shelf`, `fence`, `cnc`, `charger`, `conveyor` | Xong | Unit: phần có collider lấp đúng footprint với cả 10 loại. Integration `--verify`: bounding box thật khớp footprint, sai số < 3 cm |
| Props NVIDIA qua `fac-arena assets sync`, cache local | Xong, 18 tên ngắn trong `data/nvidia_assets.yaml` | `run_usd_props.sh`: tải, đo, dựng scene, lidar thấy prop đúng tới mm, thùng rơi xuống sàn |
| USD/mesh riêng qua `file:` (USD, OBJ/FBX/glTF/GLB/STL) | Xong | Unit và `run_usd_props.sh` |
| Footprint 2D của asset (đo lúc sync) | Xong | Validate, preview và sim dùng chung một index |
| 3 scenario mẫu: `logistics_demo`, `production_line_demo`, `assembly_cell_demo` | Xong | Unit: mọi file robot mẫu đều validate được và vẽ được preview |
| Profile `openarm_ridgeback` (mobile manipulator) | Xong | `run_assembly.sh`: arm, lift, gripper (mimic), cmd_vel, IMU, chuỗi TF tới end effector |
| Sensor camera | Xong | `run_assembly.sh`: 640×480 rgb8, đúng 15.0 ảnh/s sim, `camera_info` fx 337.2 |
| ros2_control cho tay máy | **Đã chuẩn bị, chờ apt.** Compile, runner và launch đã viết. Phía runner đã chạy thử, controller_manager chưa chạy được | Unit (10 test); runner bám `sim/joint_command` sai số ≤ 1 mrad |
| Ví dụ MoveIt (so101) | **Chưa làm, chờ apt** | |
| Ví dụ Nav2 multi-robot (slam_toolbox) | **Chưa làm, chờ apt** | |
| Ngân sách sensor, đo 8 robot trên 50×30 m (đo lại trên 150×90 m sau khi nhân 3) | Xong | `test/perf/measure_perf.py`, số liệu ở dưới |
| Preview PNG (`fac-arena preview`) | Xong | Unit |
| Kéo object trong GUI rồi ghi ngược vào YAML (`/arena/export_layout`) | Xong | `run_layout_export.sh` |

## Cách chạy

```bash
source scripts/env.sh

fac-arena list                                     # scenario và profile tìm thấy
fac-arena assets sync logistics_demo               # tải và đo asset của scenario một lần (mặc định launch cũng tự làm)
fac-arena assets list
fac-arena preview logistics_demo -o /tmp/logistics.png --robots robots_8.yaml

ros2 launch fac_arena_bringup arena.launch.py scenario:=logistics_demo robots:=robots_8.yaml
ros2 launch fac_arena_bringup arena.launch.py scenario:=assembly_cell_demo gui:=true

# Sửa layout: kéo object trong cửa sổ Isaac (prim /World/Factory/Objects/<tên>), rồi
ros2 service call /arena/export_layout std_srvs/srv/Trigger
```

`robots:=` nhận đường dẫn, hoặc tên file nằm cạnh `scenario.yaml` (ví dụ `robots_8.yaml` của `logistics_demo`).

| Scenario | Hall | Object | `robots.yaml` mặc định |
|---|---|---|---|
| `logistics_demo` | 150×90 m | 22 entry (118 object sau khi bung array) | 4 ridgeback. `robots_8.yaml`: 8 ridgeback |
| `production_line_demo` | 120×75 m | 20 entry | 2 so101, 2 ridgeback |
| `assembly_cell_demo` | 60×45 m | 18 entry (37 object) | 2 so101, 1 ridgeback, `mm_1` (openarm_ridgeback, có camera ngực) |
| `empty_hall` | 90×60 m | 4 entry | 2 ridgeback, 1 so101 (cùng robot như Phase 1, pose dời theo layout mới) |

### Nhân 3 kích thước xưởng (2026-12-23)

Theo yêu cầu, mặt bằng của cả 4 scenario mẫu được nhân 3. Trước đó lần lượt là 50×30, 40×25, 20×15 và 30×20 m.
- `hall.size` và `pillars.spacing` nhân 3. Chiều cao hall giữ nguyên.
- Object và robot giữ kích thước thật, nên lối đi và quãng đường dài gấp 3.
- Vị trí được nhân theo **cụm chức năng**, không nhân từng toạ độ:
  - Cụm là các thứ đi cùng nhau, ví dụ một dãy kệ cùng zone của nó; băng tải + CNC + tay máy của một dây chuyền; cell lắp ráp cùng hàng rào; trạm sạc + dock.
  - Cả cụm dời sao cho tâm tới đúng 3 lần tâm cũ, bên trong cụm giữ nguyên.
  - Nếu nhân từng toạ độ thì tay máy rời khỏi bệ, thùng rời khỏi kệ, băng tải đứt đoạn và hàng rào bị hở.
- Cụm sát tường giữ nguyên khoảng cách tới tường, chỉ nhân 3 theo chiều dọc tường. Gồm trạm sạc ở cả 3 scenario mẫu, cùng kệ linh kiện và bình chữa cháy của `assembly_cell_demo`.
- Dãy thiết bị gắn tường đặt cách quãng (bình chữa cháy và tủ điện của `logistics_demo`, bình chữa cháy của `production_line_demo`) nhân 3 bước. Mọi array khác giữ nguyên bước.
- Đèn trần vẫn theo lưới khoảng 10 m, nên số đèn tăng khoảng 9 lần. Ví dụ `logistics_demo` từ 15 lên 135 đèn.
- Preview dùng bước lưới 10 m cho hall dài hơn 60 m.
- Các test dùng toạ độ cũ đã cập nhật:
  - 3 test trong `test_compile.py`.
  - `run_empty_hall.sh`: pose ngoài hall giờ là x 95.
  - `check_empty_hall.py`: khoảng cách từ `dock_a` tới tường nam giờ là 13 m.

## Asset

- **`builtin:`** dựng bằng code nên không cần mạng. Tham số (kích thước, số bay và tầng của kệ, chiều dài băng tải...) xem trong `fac_arena_core/catalog.py`. Lỗi gõ sai tên tham số được báo ngay khi validate.
- **`nvidia:`** nhận tên ngắn (`nvidia:pallet`, `nvidia:forklift`...) hoặc đường dẫn bất kỳ dưới asset root 6.0 (`nvidia:Isaac/Props/...usd`). `fac-arena assets sync` tải asset kèm mọi thứ nó tham chiếu (layer, MDL, texture) về `~/.cache/fac_arena/assets/Isaac/6.0/`. Sau đó scenario chạy được offline. Cache hiện tại khoảng 745 MB (14 asset NVIDIA, 4 file riêng).
- **`file:`** nhận USD hoặc mesh, đường dẫn tính từ thư mục scenario. Mesh được convert sang USD trong lúc sync.
- Index (`~/.cache/fac_arena/assets/index.json`) lưu cho mỗi asset: USD local, đơn vị, trục up, bounding box (Z-up, mét) và có sẵn collider/rigid body hay không. Compile lấy footprint và chiều cao từ đây, nên validate, preview và sim khớp nhau.
- Tên ngắn chưa sync vẫn validate được, vì kích thước đã đo sẵn trong `nvidia_assets.yaml`. Đến bước compile để chạy thì asset phải có trong cache. Launch mặc định có `sync_assets:=true`, tự sync phần còn thiếu trước khi mở Isaac.
- Runner `--verify` so bounding box thật của từng object với footprint compile đã dùng và log `VERIFY FAIL` khi lệch quá 3 cm. Integration test dùng cờ này.

## Hiệu năng

Đo bằng `python3 test/perf/measure_perf.py <scenario> --robots <file>`: headless, không giữ realtime (`--fast`), nên RTF cho thấy còn dư bao nhiêu. RTF = giây sim / giây thực, 1 frame = 1/60 s sim.

| Cấu hình | Robot và sensor | Frame | RTF | VRAM thêm |
|---|---|---:|---:|---:|
| `logistics_demo` + `robots_8.yaml` (150×90 m, 118 object, 135 đèn) | 8 ridgeback, 8 lidar 2D, 8 IMU | 12.1 ms | **1.38** | +1.4 GB |
| `assembly_cell_demo` mặc định (60×45 m) | 2 so101, 1 ridgeback, `mm_1` có 1 camera 640×480 | 22.4 ms | 0.75 | +1.9 GB |
| `assembly_cell_demo`, bỏ camera | như trên, không camera | 9.9 ms | 1.69 | +1.4 GB |

Mục tiêu đã chốt là RTF ≥ 0.8 cho 8 AMR có lidar 2D chạy headless. **Đạt, 1.38.** Scene có camera chậm hơn thời gian thực, xem mục ngân sách bên dưới.

Bảng trên đo lại sau khi nhân 3 kích thước xưởng. Trước khi nhân 3, ba cấu hình lần lượt đạt RTF 1.39, 0.76 và 1.51. Hall lớn hơn và số đèn nhiều hơn không làm chậm thêm khi chạy headless.

Ba thay đổi đã đưa 8 AMR (`empty_hall` cũ, 30×20 m, trước khi nhân 3) từ RTF 0.70 lên 1.66:

| Bước | Frame | RTF |
|---|---:|---:|
| Runner Phase 1 | – | 0.70 |
| Lidar raycast chỉ bắn tia khi sắp tới lượt scan | 18.8 ms | 0.89 |
| Drive và IMU tính vector hoá cho cả nhóm robot | 15.2 ms | 1.10 |
| PhysX chạy CPU thay vì GPU | 10.0 ms | 1.66 |

## Ngân sách sensor và physics

- **Lidar 2D raycast** chỉ bắn tia ở frame ngay trước lượt scan (cơ chế gate). Sensor PhysX gốc bắn ở mọi physics step (120 Hz), dù scan chỉ publish 10 Hz. Khi gate, 8 lidar tốn khoảng 1 ms/frame thay vì 5.9 ms. Scan vẫn đúng 10.0 Hz theo stamp.
- **Camera render ở mọi frame, bất kể `hz`.** Camera đầu tiên tốn khoảng 10–13 ms/frame, mỗi camera thêm tốn khoảng 5–9 ms. Độ phân giải ảnh hưởng ít: một camera trong scene trống (frame trống 2.3 ms) cho frame 12.5 ms ở 320×240 và 15.4 ms ở 1280×720. Chưa tắt được camera giữa hai lượt chụp, lý do ở mục phát hiện số 3.
- **`budget.rendered_sensors`** trong scenario, mặc định 1. Validate cảnh báo khi số camera cộng sensor RTX vượt con số này. Muốn chấp nhận chạy chậm hơn realtime thì tăng giá trị.
- **`physics.device`** mặc định là `cpu`. Ở các scene này, GPU dynamics tốn thêm khoảng 5 ms/frame cố định (physics 6.2–6.6 ms so với 1.3–2.9 ms trên CPU). Đặt `gpu` khi scene có rất nhiều rigid body. `deterministic: true` bắt buộc dùng `cpu` và validate sẽ báo lỗi nếu không.

## Sửa layout trong GUI (`/arena/export_layout`)

1. Mở arena với `gui:=true`. Chọn prim gốc của object (`/World/Factory/Objects/<tên>`) rồi kéo hoặc xoay trong viewport.
2. Gọi `ros2 service call /arena/export_layout std_srvs/srv/Trigger`. Service ghi pose mới của những object đã dịch quá 1 mm hoặc xoay quá 0.05° vào `scenario.yaml`. Chỉ các số `x, y, z, yaw` thay đổi; comment, thứ tự và cách viết (flow hay block, `yaw` hay `yaw_deg`) được giữ nguyên.
3. File gốc trước lần export đầu tiên của mỗi run được lưu ở `runs/<id>/scenario.yaml.before_export`.

Giới hạn:
- Một array (`array: {count, step}`) phải được kéo nguyên khối. Kéo riêng một phần tử thì service báo lại, không ghi.
- Object bị nghiêng (roll/pitch) cũng chỉ được báo lại.
- Robot không được export, vì pose bắt đầu của robot nằm trong `robots.yaml`.

## ros2_control (đã chuẩn bị, chờ gói apt)

Bật cho từng robot bằng `ros.control: ros2_control`, ví dụ trong file robot: `overrides: {ros: {control: ros2_control}}`. Profile `so101` có sẵn `arm_controller` (joint 1–5) và `gripper_controller`, cả hai là JointTrajectoryController.

Compile làm 4 việc:
- Chọn joint dưới ros2_control. Mặc định là mọi joint có position target; mimic joint không bao giờ được chọn, vì RSP tự tính.
- Kiểm tra mỗi controller chỉ dùng các joint đó.
- Chèn block `<ros2_control>` (TopicBasedSystem trên `/<tên>/sim/joint_command` và `/<tên>/sim/joint_states`) vào URDF cho ROS. URDF cho Isaac không đổi, nên cache USD không bị ảnh hưởng.
- Ghi `runs/<id>/robots/<tên>.controllers.yaml`.

Thiếu gói thì validate báo lỗi kèm lệnh cài, trước khi mở Isaac.

Runner publish mọi joint lên `sim/joint_states` và nhận lệnh từ `sim/joint_command`. Khi đó `/<tên>/joint_states` do `joint_state_broadcaster` publish, còn runner chỉ thêm các joint nằm ngoài ros2_control (bánh xe, joint thụ động). Launch bật `/<tên>/controller_manager`, cùng một spawner cho `joint_state_broadcaster` và các controller.

Đã chạy thử phía runner bằng cách giả `sim/joint_command` như TopicBasedSystem gửi: 6 joint của so101 tới đích, sai số ≤ 1 mrad. Runner không subscribe `joint_command` và không publish `joint_states`. Chuỗi đầy đủ controller_manager → JTC → runner sẽ test sau khi cài gói.

Cần xử lý ở Phase 3: sau `ResetSimulation`, tay máy về pose ban đầu nhưng JTC vẫn giữ lệnh cũ, nên tay máy quay lại vị trí trước khi reset. Lúc reset, arena phải khởi động lại các controller.

## Phát hiện khi làm Phase 2

1. **RaycastSensor của PhysX bắn tia ở mọi physics step**, không theo tần số publish. Cách xử lý: runner đăng ký sensor C++ ở frame trước lượt scan và gỡ ra sau khi đọc. Mỗi lần tạo lại tốn khoảng 10 µs.
2. **GPU dynamics (mặc định của PhysX) tốn khoảng 5 ms/frame cố định** ngay cả với 1 robot. Cách xử lý: mặc định dùng CPU và broadphase MBP, còn `physics.device: gpu` để tuỳ chọn.
3. **Không gate được camera.** Tắt update của render product (`set_updates_enabled`) làm NGX crash khi bật lại (CreateFeature 0xbad00002, feature DLSS Ray Reconstruction). Lỗi xảy ra với renderer mặc định, kể cả khi đổi anti-aliasing hoặc tắt denoiser. `hydraTickRate` không có tác dụng, và tham số `renderer=` của SimulationApp bị Isaac 6.0.0.1 bỏ qua. Cách xử lý: giữ graph camera chuẩn và đặt ngân sách sensor.
4. **Material MDL của NVIDIA import module "anh em" và texture mà USD không liệt kê** (`using .::OmniUe4Base import *;`, `texture_2d("./Textures/...")`). Chỉ mirror theo dependency của USD thì thiếu file và material không load được khi chạy offline. Cách xử lý: lúc sync, đọc tiếp từng file MDL (`mdl_dependencies`).
5. **Tay máy bị võng với solver TGS** dù drive rất cứng: OpenArm võng 1–3 mrad, lift 4 mm. Cách xử lý: `import.gravity_compensation` (regex tên link) tắt trọng lực trên các link đó, giống controller của robot thật tự gánh trọng lượng tay.
6. **Drive cứng trên link cổ tay và ngón nhẹ cần armature** (0.01 kg·m², lấy từ `sim.yaml` của openarm_ridgeback_sim) để không dao động.
7. **`<mimic>` trong URDF được importer của Isaac 6 chuyển thành mimic joint.** Joint đi theo không cần drive. Đã kiểm chứng ngón 2 bám ngón 1 với sai số < 5e-3 rad.
8. **Lịch publish phát 2 message liền nhau sau khi trễ quá một chu kỳ** (lỗi có từ Phase 1, lidar gated làm dễ gặp hơn). Cách xử lý: trễ dưới một chu kỳ thì giữ lịch, để tần số trung bình vẫn đúng `hz`; trễ hơn thì bắt đầu lại lịch từ thời điểm hiện tại.
9. **Script test:** `setsid` fork ra process mới, nên PID nhận được không phải của runner và kill không dừng được runner. Test chạy runner làm process con trực tiếp và dừng bằng PID.
10. **Node rclpy không được định nghĩa thuộc tính `_clock`**, vì rclpy dùng tên này bên trong. Đặt trùng sẽ ghi đè lên clock nội bộ của node và gây lỗi khó hiểu.

## Kết quả test

- **Unit:** chạy bằng `python3 -m pytest src/fac_arena_core/test src/fac_arena_sim/test`. Mới trong Phase 2: catalog/asset, compile USD object, sensor và budget, scenario mẫu, layout export, ros2_control, cùng toán vector hoá và lịch publish của runner, hàng đợi service và trình đọc MDL.
- **Integration** (headless, mỗi script vài phút):

| Script | Kiểm tra |
|---|---|
| `test/integration/run_empty_hall.sh` | Như Phase 1 (19 check). Tần số giờ đo theo stamp: scan 10.0, odom 50.2, IMU 60.0 Hz |
| `test/integration/run_usd_props.sh` | Sync asset NVIDIA và `file:`, bounding box khớp footprint, lidar thấy prop, thùng dynamic rơi đúng |
| `test/integration/run_assembly.sh` | Camera (ảnh, tần số, `camera_info`), lệnh khớp cho `mm_1`, gripper mimic, cmd_vel, IMU, TF |
| `test/integration/run_layout_export.sh` | Export khi chưa dời gì, dời 2 object qua `/set_entity_state`, file chỉ đổi các dòng pose, export lần 2 không ghi gì |
| `python3 test/perf/measure_perf.py` | RTF, frame time, VRAM của một scenario |

Sau khi nhân 3 kích thước xưởng, đã chạy lại hai script:
- `run_empty_hall.sh` pass 5/5 với 19 check. Lidar đo tường nam cách 13.0 m, reset xong vẫn đúng 13.0 m.
- `run_assembly.sh` pass 10/10.

## Còn lại của Phase 2 (sau khi cài gói apt)

```bash
sudo apt update && sudo apt install -y ros-jazzy-simulation-interfaces ros-jazzy-ros2-control \
  ros-jazzy-ros2-controllers ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-slam-toolbox \
  ros-jazzy-moveit
```
Sau khi cài:
1. Build `topic_based_ros2_control`.
2. Test chuỗi ros2_control đầy đủ.
3. Ví dụ MoveIt cho so101: SRDF tự viết, IK chỉ theo vị trí vì tay có 5 DOF.
4. Ví dụ Nav2 + slam_toolbox cho nhiều AMR. Sau khi nhân 3, hall dài tới 150 m mà lidar của ridgeback chỉ đo xa 20 m, nên giữa hall robot chủ yếu thấy kệ và cột. Cần kiểm tra SLAM còn bám được trong điều kiện này.
5. Bỏ phần `scripts/env.sh` đang mượn tạm `simulation_interfaces` của Isaac.
