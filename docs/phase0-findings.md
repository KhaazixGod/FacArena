# Phase 0: kết quả spike

Đo ngày 2026-12-22 trên RTX 3070 Ti 8 GB, Isaac Sim 6.0.0.1 (pip, `~/env_isaac`), ROS 2 Jazzy. Code spike nằm trong `spikes/`, cách chạy lại ở [cuối file](#chạy-lại-spike).

## Tóm tắt

| Câu hỏi | Kết quả | Hệ quả cho Phase 1+ |
|---|---|---|
| (a) `ResetSimulation` đưa robot về pose ban đầu? | **Có.** Sai số 0.0 mm / 0.0°, gọi service mất 0.11 s | Dùng `isaacsim.ros2.sim_control`. Mọi robot và object được dựng lúc authoring, không qua `SpawnEntity` |
| (b) `rclpy` chạy chung process với Isaac? | **Có**, với điều kiện gọi `rclpy.init(signal_handler_options=NO)` trước khi bật sim_control | Viết `/arena/*` bằng rclpy ngay trong runner, không cần generic node của OmniGraph |
| (c) Mirror props NVIDIA về máy và chạy offline? | **Có.** 6/6 asset chạy offline, tổng 458 MB | `fac-arena assets sync` dựa trên code spike này (Phase 2) |
| (d) 8 ridgeback có RTX lidar: VRAM và RTF? | VRAM không phải vấn đề, peak 4.0/8 GB. Nhưng **RTF chỉ 0.22–0.31**. Với lidar raycast PhysX + Fabric + tắt viewport, **RTF đạt 0.90** | Runner bật Fabric và tắt viewport khi headless. Lidar 2D mặc định dùng raycast, RTX để tuỳ chọn (đã duyệt) |

## (a) Reset

Cảnh thử: hall 20×12 m, 1 ridgeback import từ URDF, chạy kinematic drive, pose bắt đầu (4.0, 3.0, yaw 30°). Robot chạy 6 s rồi gọi `/reset_simulation`.

- Kết quả `RESULT_OK` sau 0.11 s. Sau reset robot về đúng pose đã author, sai số 0.0 m / 0.0°.
- sim_control cung cấp đủ 21 service/action của `simulation_interfaces`: `reset_simulation`, `step_simulation`, `simulate_steps` (action), `get/set_simulation_state`, `get/set_entity_state`, `get_entities(_states)`, `get_entity_info/bounds`, `spawn_entity/entities`, `delete_entity`, `get_spawnables`, `load/unload_world`, `get_current_world`, `get_available_worlds`, `get_simulator_features`.
- Cách sim_control reset: `timeline.stop()`, đợi 1 frame, xoá các prim có attribute `simulationInterfacesSpawned` (tức là đã tạo bằng `SpawnEntity`), rồi `timeline.play()`. Vì vậy mọi thứ được author lúc dựng arena đều quay về trạng thái ban đầu.

Hệ quả:
- Builder phải author toàn bộ robot và object lúc dựng xưởng. `SpawnEntity` chỉ dùng cho những thứ muốn biến mất khi reset.
- State Python trong runner (lệnh drive, referee, task server) không thuộc phạm vi sim_control, nên runner phải tự reset khi nhận event timeline STOP.
- Sau reset, kinematic drive vẫn chạy (bám lệnh 96%), vì view `Articulation` tự bind lại khi có `PHYSICS_READY`.
- Khi bật Fabric (xem phần d), kết quả vẫn như vậy: sai số 0.0 mm / 0.0°, drive bám lệnh 99–104%.
- **`/clock` quay về 0 sau mỗi lần reset** (đo được: trước reset 6.7 s, 2.5 s wall sau reset còn 1.78 s). Các node dùng `use_sim_time` như TF buffer, Nav2, MoveIt và referee sẽ thấy thời gian chạy lùi. Cách xử lý sẽ quyết định khi làm Phase 3.

## (b) rclpy trong process Isaac

- `rclpy` của hệ thống (`/opt/ros/jazzy/lib/python3.12/site-packages`) import được trong Python của Isaac, vì cả hai cùng là Python 3.12.
- Từ trong Isaac, publish `/arena/probe` thì process khác nhận được, và subscribe `cmd_vel` nhận đủ 106 msg.
- **Điều kiện:** gọi `rclpy.init(signal_handler_options=SignalHandlerOptions.NO)` **trước** khi bật `isaacsim.ros2.sim_control`.
  - Nếu để signal handler mặc định, Ctrl+C sẽ shutdown context của rclpy, khiến executor thread ném `ExternalShutdownException` và Kit không teardown sạch được.
  - Khi đã init trước, `rclpy.init()` của sim_control ném `RuntimeError` rồi tự bắt lỗi đó, nên hai bên dùng chung một context.
- `ROS2ServiceManager` của sim_control có `register_service()`, nên các service của arena như `/arena/export_layout` hay `/arena/equipment/*` có thể dùng chung node và executor của nó.

## Kinematic drive (phát hiện thêm khi làm a/b)

- Mỗi `PHYSICS_PRE_STEP` ghi vận tốc phẳng lên root articulation. Đo theo sim time, robot bám lệnh trong khoảng ±5%: quay tại chỗ 104%, đi thẳng 102%, sau reset 96%. Probe chạy 10 Hz, nên cửa sổ đo 2 s có sai số khoảng ±5%.
- **Bánh xe phải dùng material frictionless có `physxMaterial:frictionCombineMode = min`.** Với mặc định `average`, ma sát còn lại là (0 + 0.5)/2 = 0.25: đi thẳng vẫn đạt 107% vì bánh lăn tự do, nhưng quay tại chỗ chỉ đạt **78%** vì bánh phải trượt ngang.

## (c) Asset NVIDIA

Mirror từ `https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Isaac/6.0` về `~/.cache/fac_arena/assets/Isaac/6.0/`, giữ nguyên cây thư mục.

| Asset | File | MB | Tải (s) | Offline |
|---|---:|---:|---:|---|
| `Props/Pallet/pallet.usd` | 4 | 25.2 | 6.0 | OK |
| `Props/KLT_Bin/small_KLT.usd` | 6 | 22.0 | 4.5 | OK |
| `Props/Forklift/forklift.usd` | 7 | 60.3 | 8.7 | OK |
| `Props/Conveyors/ConveyorBelt_A05.usd` | 30 | 178.7 | 19.2 | OK (sau khi sửa lỗi bên dưới) |
| `Sensors/NVIDIA/Example_Rotary_2D.usda` | 1 | 0.0 | 0.8 | OK |
| `Environments/Simple_Warehouse/warehouse.usd` | 139 | 214.9 | 26.0 | OK (3432 prim) |

- Mọi đường dẫn trong asset đều là đường dẫn tương đối, nên chỉ cần mirror đúng cây thư mục là dùng được, không phải sửa layer.
- MDL gốc (`OmniPBR`, `OmniGlass`) có sẵn trong Isaac (`kit/mdl/core`), không cần tải.
- Dependency closure phải tính bằng resolver của Kit (`UsdUtils.ComputeAllDependencies`), vì như vậy mới lấy được cả MDL và texture.
- **Lỗi đã gặp:** resolver trả về đường dẫn đã URL-encode (`Material%20Library`). Tên file local phải được decode trước khi lưu, nếu không MDL và texture sẽ bị unresolved khi chạy offline. Đã sửa trong spike.
- Bucket S3 cho phép list, nên `fac-arena assets sync` có thể duyệt catalog.
- Config RTX lidar (`Lidar.create(config=…)`) cũng tải từ asset root. Khi chạy offline phải mirror cả `Isaac/Sensors` và dùng `usd_path=`.
- Băng tải rất nặng (mỗi biến thể A01–A49 nặng 13–114 MB), nên chỉ sync những asset mà scenario thực sự tham chiếu.

## (d) Hiệu năng

Máy đo: RTX 3070 Ti desktop (310 W), i9-10900, driver 595.
Cảnh đo: hall 50×30 m có cột, 8 ridgeback chạy vòng tròn bằng kinematic drive, physics 120 Hz (TGS), headless, tắt rate limit. Mỗi frame của app tương ứng 1/60 s sim time, nên **RTF = (frame/s) / 60**. VRAM ghi trong bảng là phần tăng thêm so với lúc idle (idle khoảng 1 GB do desktop).

| Cấu hình | ms/frame | RTF | VRAM thêm | Ghi chú |
|---|---:|---:|---:|---|
| Hall trống, 0 robot, tắt viewport | 2.3 | 7.1 | 1.4 GB | chi phí nền của Kit |
| 8 robot đứng yên, tắt viewport | 18.6 | 0.90 | 1.7 GB | |
| 8 robot chạy, tắt viewport | 26.3 | 0.63 | 1.7 GB | drive callback 0.9 ms/step |
| 8 robot chạy, có viewport (mặc định) | 37.9 | 0.44 | 1.8 GB | |
| 4 robot + RTX lidar + ROS | 51.8 | 0.32 | 2.5 GB | |
| 8 robot + RTX lidar + ROS | 75.2 | 0.22 | 3.0 GB | câu hỏi (d) gốc |
| 8 robot + RTX lidar + ROS, tắt viewport, `RaytracedLighting` | 67.6 | 0.25 | 2.8 GB | |
| **8 robot chạy, Fabric, tắt viewport** | **11.5** | **1.45** | 1.7 GB | |
| 8 robot chạy, Fabric, tắt viewport, physics 60 Hz | 6.9 | 2.41 | 1.7 GB | |
| 8 robot chạy, Fabric, có viewport | 26.0 | 0.64 | 1.8 GB | viewport tốn khoảng 14.5 ms/frame |
| **8 robot + lidar raycast 270 tia + ROS, Fabric, tắt viewport** | **18.5** | **0.90** | 1.7 GB | scan 10 Hz theo sim time |
| 8 robot + RTX lidar + ROS, Fabric, tắt viewport | 54.0 | 0.31 | 2.8 GB | khoảng 5.3 ms/lidar/frame |

Nguyên nhân chính:
1. **Không bật Fabric:** mỗi physics step PhysX ghi transform và velocity của mọi link về USD. Bật Fabric bằng `SimulationManager.enable_fabric(True)` giảm từ 26.3 xuống 11.5 ms/frame. Đổi lại, USD không còn được cập nhật pose trong lúc sim chạy: ground truth phải đọc qua tensor API hoặc Fabric, còn các node OmniGraph và RTX đã hỗ trợ Fabric sẵn.
2. **Viewport headless:** Isaac 6 vẫn render viewport 1280×720 `RealTimePathTracing` dù không ai xem, tốn khoảng 14.5 ms/frame. `disable_viewport_updates` tắt được phần này. Render product của sensor vẫn chạy bình thường.
3. **RTX lidar:** mỗi lidar tốn khoảng 5.3 ms/frame, vì RTX lidar được render ở mọi frame. Lidar raycast PhysX (`isaacsim.sensors.experimental.physics.Raycast`, 270 tia, tính trên CPU, publish `LaserScan` bằng rclpy trong process) tốn khoảng 0.9 ms/lidar/frame. Lidar PhysX kiểu cũ (`isaacsim.sensors.physx`) không còn trong Isaac 6.
4. Lidar quay đúng 10 Hz theo **sim time**. `ros2 topic hz` đo theo wall time nên hiện ra 10 × RTF (2.2–3.2 Hz trong các lần đo không Fabric).

Ngân sách đề xuất cho máy này, với mục tiêu RTF ≥ 0.8 (frame ≤ 20.8 ms), headless, Fabric, tắt viewport:
- 8 AMR dùng lidar raycast ở 120 Hz đạt RTF khoảng 0.9. Chuyển physics xuống 60 Hz thì còn dư khoảng 1 RTX lidar.
- Mỗi RTX lidar thêm vào tốn khoảng 4.4 ms/frame so với lidar raycast. Ở 120 Hz với 8 AMR, không còn chỗ cho RTX lidar nào nếu muốn giữ RTF ≥ 0.8.
- Khi chạy GUI (cần viewport), 8 AMR + lidar raycast ước khoảng 33 ms/frame, tức RTF khoảng 0.5. Mức này đủ cho dev và debug.
- Camera RTX (Phase 2) cũng render theo frame nên sẽ đắt tương tự RTX lidar. Sẽ đo khi làm Phase 2.

## Quyết định sau Phase 0 (2026-12-22)

Đã duyệt và đã cập nhật vào `docs/PLAN.md`:
1. **Lidar 2D mặc định dùng raycast PhysX.** Khai báo `engine: rtx` khi cần mô hình lidar thật (nhiễu, vật liệu, mẫu quét của hãng).
2. **Runner luôn bật Fabric. Khi headless thì tắt viewport.** `gui:=true` giữ viewport.
3. **Chốt mục tiêu RTF ≥ 0.8** cho 8 AMR có lidar 2D, chạy headless.

Không đưa vào plan:
- Gợi ý physics 60 Hz cho scenario chỉ có AMR. Mặc định vẫn 120 Hz, scenario muốn khác thì tự đặt `physics.hz`.
- Cách xử lý `/clock` khi reset. Hành vi `/clock` quay về 0 vẫn được ghi ở phần (a), sẽ quyết định cách xử lý khi làm Phase 3.

Các điểm dưới đây là chi tiết triển khai, sẽ áp dụng luôn trong Phase 1:
- `rclpy.init` không có signal handler, gọi trước sim_control.
- Wheel material dùng `frictionCombineMode = min`.
- Asset mirror decode URL trước khi lưu.
- State của runner tự reset khi có event timeline STOP.

## Ghi chú setup

- Chưa cài các gói apt `ros-jazzy-simulation-interfaces`, `ros-jazzy-ros2-control`, `ros-jazzy-ros2-controllers` vì cần sudo. Trong lúc chờ, `spikes/run_spike_reset.sh` mượn bản `simulation_interfaces` đóng gói sẵn trong Isaac thông qua một shim.
- `topic_based_ros2_control` không có branch `jazzy`, nên pin vào tag `0.3.0`. Đây là release đã có CI cho Jazzy. `main` chỉ thêm nhánh code cho `hardware_interface` ≥ 6.
- Skeleton 5 package build OK. Nhờ `--symlink-install`, Python của Isaac import thẳng được package trong workspace, không phải cài gì vào `~/env_isaac`.

## Chạy lại spike

```bash
source scripts/env.sh
spikes/run_spike_reset.sh /tmp/fac_arena_spikes [--fabric]   # (a) + (b), thêm --fabric để chạy chế độ Fabric
$ISAAC_PYTHON spikes/spike_assets.py                          # (c), mặc định 6 asset ở trên
spikes/run_spike_perf.sh /tmp/fac_arena_spikes budget         # (d) bảng gốc: RTX lidar, viewport, renderer
spikes/run_spike_perf.sh /tmp/fac_arena_spikes breakdown      # (d) chi phí từng phần
spikes/run_spike_perf.sh /tmp/fac_arena_spikes options        # (d) Fabric, 60 Hz, raycast/RTX
```
Mỗi bộ ghi ra `perf_<bộ>.jsonl` trong thư mục log. Một cấu hình mất khoảng 1–2 phút.
