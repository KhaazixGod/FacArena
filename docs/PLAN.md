# FacArena: Arena nhà máy trên Isaac Sim 6 + ROS2 Jazzy

## Context
Cần một arena mô phỏng nhà máy công nghiệp dùng chung cho ba mục đích:
- **Benchmark / thi đấu**
- **Dev & test thuật toán**: Nav2, MoveIt, perception
- **Học máy**: RL bằng Isaac Lab, thu demo tay máy

Arena được dựng theo **scenario**. Scenario cụ thể sẽ thiết kế sau, nên bây giờ chỉ làm framework: schema, builder và bộ asset, không hardcode layout. Robot được **import từ folder description** (URDF/xacro). **Điểm bắt đầu của robot khai báo trong file YAML.**

Hiện trạng:
- `/home/pread/Projects/FacArena` đang trống.
- Máy: Ubuntu 24.04, ROS2 Jazzy, Isaac Sim **6.0.0.1** cài bằng pip tại `~/env_isaac` (Python 3.12, cùng version với Jazzy), RTX 3070 Ti 8GB, 46GB RAM, Docker.
- `so101_env` và `isaacsim-env-test` đã giải quyết được nhiều vấn đề Isaac + ROS2, sẽ dùng lại.

Kết quả mong muốn:
```bash
ros2 launch fac_arena_bringup arena.launch.py scenario:=logistics_demo robots:=my_robots.yaml
```
Lệnh này sẽ:
- Dựng xưởng theo YAML.
- Import và spawn 4–8 robot (AMR, tay máy, mobile manipulator) đúng pose, mỗi robot một namespace ROS2.
- Cho phép reset/step qua `simulation_interfaces`.
- Chạy referee chấm điểm và xuất báo cáo.

## Quyết định đã chốt (từ 3 vòng hỏi)
| Hạng mục | Chốt |
|---|---|
| Simulator | Isaac Sim 6.0 + ROS2 Jazzy, 2 process nói chuyện qua DDS |
| Robot | AMR/AGV (diff, mecanum), tay máy cố định, mobile manipulator. Nhiều robot trong một scenario |
| Loại xưởng | Kho/logistics, dây chuyền sản xuất, cell lắp ráp |
| Asset | Vỏ xưởng parametric + props NVIDIA cache về máy (pin 6.0) + USD/mesh riêng |
| Quy mô | 4–8 robot. Hall mẫu lớn nhất 150×90 m (ban đầu khoảng 50×30 m, nhân 3 theo yêu cầu ngày 2026-12-23) |
| RL | Isaac Lab |
| Mở rộng đã duyệt | Người & xe di chuyển · thiết bị hoạt động · task/mission · batch runner + leaderboard · teleop/demo tay máy · Docker · CI + đo hiệu năng · preview/editor scenario |

## Kiến trúc
```
scenario.yaml ─┐
robots.yaml ───┼─► fac_arena_core.compile  (Python hệ thống, chạy ngay trong launch)
profiles/*.yaml┘   validate schema → resolve description → xacro → URDF → kiểm tra pose
                   └─► runs/<id>/run_spec.json   (spec đã chuẩn hoá, lưu kèm báo cáo)
                                   │
         ┌─────────────────────────┴────────────────────────────┐
         ▼ Isaac process (~/env_isaac/bin/python3)              ▼ ROS2 process (hệ thống)
 fac_arena_sim.runner --spec run_spec.json               robot_state_publisher × N (namespace)
  ├ world builder   → /World/Factory      (cache USD)    controller_manager (arm, topic_based)
  ├ robot importer  → /World/Robots/<ns>  (cache USD)    referee, task server
  ├ OmniGraph ROS2: clock, tf, joint, cmd_vel, sensor    RViz / Nav2 / MoveIt / code đội thi
  └ isaacsim.ros2.sim_control  (reset / step / state)
```
Nguyên tắc thiết kế:
- **Compile chạy ngoài Isaac.** Parse, validate và resolve đều chạy bằng Python hệ thống, nơi đã có `jsonschema`, `yaml`, `xacro`:
  - YAML sai bị báo lỗi ngay, không phải đợi Isaac khởi động mất vài chục giây.
  - Runner chỉ đọc `run_spec.json`, nên không phải cài thêm gì vào `~/env_isaac`.
  - Mỗi lần chạy tái lập được, cần cho batch runner và leaderboard.
- **Schema viết bằng JSON Schema** (`fac_arena_core/schema/*.schema.json`). Schema dùng để validate, đồng thời cho VSCode autocomplete YAML qua `yaml-language-server`, nên sau này viết scenario sẽ nhanh.
- **Robot = description + profile.**
  - Description giữ nguyên bản gốc, không sửa.
  - Profile YAML chứa phần riêng cho sim: kiểu base, drive gains, sensor, ROS interface.
  - Thêm robot mới chỉ cần viết thêm một profile.
- **Quy ước chung:**
  - Z-up, đơn vị mét, theo REP-103/105.
  - Namespace = tên robot. TF theo kiểu Nav2 multi-robot (`/<ns>/tf`, frame không prefix), có tuỳ chọn `tf: prefixed` để xem chung một RViz.
  - Mọi node đặt `use_sim_time`.
- **Base mecanum/omni mặc định `drive: kinematic`**: đặt vận tốc thẳng lên base, đủ nhẹ để chạy 8 robot. `drive: physical` dùng roller thật như `make_ridgeback_mecanum.py`, bật khi cần mô phỏng sát thực tế.
- **Lidar 2D mặc định là raycast PhysX** (`isaacsim.sensors.experimental.physics.Raycast`, publish `LaserScan` bằng rclpy trong runner). Khai báo `engine: rtx` khi cần mô hình cảm biến thật, mỗi chiếc tốn khoảng 4.4 ms/frame. *(chốt sau spike d)*
- **Runner luôn bật Fabric. Khi headless thì tắt viewport** (`gui:=true` để xem). *(chốt sau spike d)*
- **ROS2 interface của robot publish bằng rclpy trong runner** (spike b): clock, joint, cmd_vel, odom, tf, scan, imu dùng chung một nguồn sim time. OmniGraph chỉ dùng cho sensor RTX.
- **Reset/step/state dùng `isaacsim.ros2.sim_control`.** Extension này theo chuẩn ROS 2 `simulation_interfaces` (ResetSimulation, StepSimulation, SetEntityState, SpawnEntity…), không cần tự viết service.

## Cấu trúc repo (colcon workspace)
```
FacArena/
├── docs/PLAN.md               bản copy của plan này
├── fac_arena.repos            topic_based_ros2_control (Jazzy không có bản apt → build từ source)
├── scripts/env.sh             ISAAC_PYTHON, source Jazzy, RMW (theo so101_env/run_scene.sh)
├── scripts/ci.sh              unit test + smoke test headless
├── docker/                    (Phase 6)
└── src/
    ├── fac_arena_core/        Python hệ thống, không import omni
    │     schema/ loader.py description.py validation.py compile.py preview.py cli.py
    ├── fac_arena_sim/         chạy bằng Python của Isaac
    │     runner.py world/{shell,catalog,builder}.py world/equipment/
    │     robots/{importer,profile_apply,spawner}.py ros/graphs.py actors/
    ├── fac_arena_robots/      profiles/{ridgeback,so101,openarm_ridgeback}.yaml
    ├── fac_arena_scenarios/   scenarios/<tên>/{scenario.yaml, robots.yaml}
    ├── fac_arena_bringup/     launch/{arena,robot}.launch.py, rviz/, config/controllers/
    ├── fac_arena_referee/     referee, metrics, task server, batch runner
    ├── fac_arena_interfaces/  msg/srv: Task, TaskStatus, Score, EquipmentState
    └── fac_arena_lab/         Isaac Lab: export cell + task template (Phase 5)
```
CLI `fac-arena …` tương đương `ros2 run fac_arena_core fac-arena …`.

## Định dạng file
**robots.yaml** khai báo điểm bắt đầu. Mỗi scenario có sẵn một file mặc định, khi launch có thể thay bằng `robots:=`.
```yaml
robots:
  - name: amr_1                          # = namespace /amr_1, prim /World/Robots/amr_1
    profile: ridgeback                   # tên trong fac_arena_robots, hoặc đường dẫn tới file
    pose: {x: 2.0, y: 3.0, yaw_deg: 90}  # z bỏ trống thì đặt sát sàn; dùng yaw (rad) hoặc yaw_deg
  - name: amr_2
    profile: ridgeback
    spawn_point: dock_A                  # điểm có tên khai báo trong scenario
  - name: arm_1
    profile: so101
    pose: {x: 20.0, y: 12.0, z: 0.74, yaw: 0.0}
    overrides: {sensors: []}             # chỉnh profile cho riêng robot này
  - name: my_bot                         # import nhanh chỉ từ folder description
    description: {path: ~/robots/my_bot_description}
    base: {type: differential, left: wheel_left_joint, right: wheel_right_joint}
    pose: {x: 5.0, y: 5.0}
```
**profile** là phần sim của một robot:
```yaml
description:
  path: ~/Projects/openarm_ridgeback_ws/src/ridgeback_description   # hoặc package: <tên đã build>
  entry: urdf/ridgeback.urdf.xacro              # bỏ trống thì tự dò
  xacro_args: {}
  search_paths: [~/Projects/openarm_ridgeback_ws/src]   # nơi tìm package cho $(find …)
  # usd: …/robot.usda                           # dùng USD đã tune sẵn, bỏ qua bước import
import: {fix_base: false, collision: convex_hull}
joints: [{match: "_wheel$", target: velocity, stiffness: 0, damping: 100}]
base: {type: mecanum, drive: kinematic, wheels: [...], wheel_radius: 0.0759, max_linear: 0.5, max_angular: 0.8}
sensors:
  - {type: lidar_2d, link: front_laser, topic: scan, hz: 10}
  - {type: imu, link: imu_link, topic: imu, hz: 100}
ros: {control: cmd_vel, odom: true}
footprint: {box: [0.96, 0.79]}
```
Profile tay máy (so101): `fix_base: true`, gains đặt theo regex giống `import_openarm.py`, và `ros.control: ros2_control`.

**scenario.yaml**
```yaml
# yaml-language-server: $schema=<fac_arena_core>/schema/scenario.schema.json
name: logistics_demo
hall: {size: [50, 30], height: 9, pillars: {spacing: [10, 10]}, floor: {lanes: true}, lighting: industrial}
physics: {hz: 120, deterministic: true}
spawn_points: [{name: dock_A, pose: {x: 2, y: 2, yaw_deg: 0}}]
zones:
  - {name: storage, type: area,    polygon: [[5,5],[25,5],[25,20],[5,20]]}
  - {name: no_go_1, type: keepout, polygon: [[30,0],[34,0],[34,4],[30,4]]}
objects:
  - {asset: builtin:pallet_rack, pose: {x: 8, y: 6}, params: {bays: 3, levels: 4}, array: {count: [1, 6], step: [0, 3.2]}}
  - {asset: nvidia:<đường dẫn pallet>, pose: {x: 12, y: 4}, physics: dynamic, semantic: pallet}
  - {asset: file:assets/custom_machine.usd, pose: {x: 40, y: 20}}
# Phase 4 thêm: equipment:, actors:, tasks:
```

## Pipeline import robot
1. **Tìm package.**
   - Quét `search_paths`, thư mục cha của description và `FAC_ARENA_DESCRIPTION_PATH`.
   - Đọc `package.xml` để lập map `{package: folder}`.
   - Nhận cả package catkin/ROS1, ví dụ `ridgeback` và `agvs` trong isaacsim-env-test.
2. **Tạo virtual ament prefix trong cache**: `share/ament_index/resource_index/packages/<pkg>` và symlink `share/<pkg>`. Nhờ đó `$(find pkg)` vẫn chạy với package chưa build, package ROS1 hay folder thường.
3. **Chạy `xacro` ra URDF.** Nếu thiếu package (ví dụ `openarm_description` cần `zed_description`), báo rõ tên package và gợi ý thêm `search_paths` hoặc xacro arg.
4. **Chuẩn hoá mesh URI.**
   - Đổi `package://` thành đường dẫn tuyệt đối, xử lý cả kiểu `package://meshes/...` của agvs.
   - Bản URDF dùng `file://` sẽ được đưa cho robot_state_publisher và RViz.
5. **Import sang USD** bằng `URDFImporter`/`URDFImporterConfig` (`ros_package_paths`, `fix_base`, joint target và gains theo regex).
   - Cache tại `~/.cache/fac_arena/robots/<hash>/`, hash tính từ URDF, config import và version Isaac.
   - Import vào thư mục tạm rồi mới move sang cache, để tránh lỗi đặt tên `<stem>_N` của importer.
6. **Post-fix các quirk đã biết:**
   - Sửa `maxJointVelocity` của khớp prismatic (importer đổi nhầm rad/s sang deg/s).
   - Đổi convexHull → convexDecomposition khi profile yêu cầu.
   - Chặn gain bằng 0.
7. **Áp profile:**
   - Drive cho base: differential/holonomic controller của Isaac, hoặc kinematic.
   - Sensor: lidar 2D raycast PhysX (mặc định) hoặc RTX lidar (`engine: rtx`), camera, IMU, contact.
   - ROS2 interface theo namespace của robot: rclpy trong runner, OmniGraph cho sensor RTX.

## ROS2 interface của mỗi robot (`/<name>/…`)
- `joint_states` (pub) và `tf`/`tf_static`: Isaac publish `odom→base_link`, robot_state_publisher publish các link còn lại.
- AMR: `cmd_vel` (sub, chọn được Twist hoặc TwistStamped), `odom`, `scan`/`points`, `imu`.
- Tay máy: `topic_based_ros2_control` + `controller_manager` với JointTrajectoryController, chạy được với MoveIt.
  - Isaac dùng `sim/joint_states` và `sim/joint_command`, còn `joint_states` do joint_state_broadcaster publish.
  - Robot không dùng ros2_control thì nhận lệnh thẳng qua `joint_command`.
- Toàn cục: `/clock`, `/arena/ground_truth` và `/arena/contacts` (chỉ referee dùng), cùng các service `simulation_interfaces`.

## Roadmap
**Phase 0: Setup và spike (làm trước những phần rủi ro cao)** — *xong 2026-12-22, kết quả trong `docs/phase0-findings.md`*
- `git init` + `.gitignore` (build/ install/ log/ runs/), dựng skeleton workspace, viết `scripts/env.sh`, copy plan vào `docs/PLAN.md`.
- Cài `ros-jazzy-simulation-interfaces ros-jazzy-ros2-control ros-jazzy-ros2-controllers`, build `topic_based_ros2_control` từ source.
- Spike cần trả lời 4 câu:
  - (a) `ResetSimulation` có đưa robot về đúng pose ban đầu không?
  - (b) `rclpy` có chạy chung process với Isaac được không (để publish `/arena/*`)? Nếu không thì dùng generic ROS2 node của OmniGraph.
  - (c) Tải và cache props NVIDIA từ asset root (S3 `…/Assets/Isaac/6.0`) có ổn không?
  - (d) 8 ridgeback có RTX lidar thì tốn bao nhiêu VRAM, RTF đạt bao nhiêu?

**Phase 1: MVP, spawn robot từ YAML vào xưởng** — *xong và đã duyệt 2026-12-23; ghi chú và kết quả test trong `docs/phase1-notes.md`*
- `fac_arena_core`:
  - Schema, loader, description resolver, compile, lệnh `fac-arena validate`.
  - Validation: pose nằm trong hall, footprint không chồng lên object hay robot khác, spawn_point có tồn tại, tên không trùng.
- `fac_arena_sim`:
  - Runner và vỏ xưởng parametric: sàn, tường, cột, vạch sơn, đèn.
  - Vài object builtin: box, pallet, kệ đơn giản.
  - Importer + cache, spawner.
  - ROS2 (rclpy trong runner): clock, joint_states/joint_command, cmd_vel→base, odom, tf, lidar 2D raycast, imu. Bật Fabric, headless thì tắt viewport.
- Hai profile:
  - `ridgeback`: mecanum chạy kinematic.
  - `so101`: import từ `urdf/so101.urdf`, vì xacro gốc tham chiếu `so101_gazebo`/`so101_moveit_config` mà workspace không có.
- `arena.launch.py`, `robot.launch.py`, RViz và scenario `empty_hall` (2 ridgeback + 1 so101).
- **Xong khi** đạt đủ các điểm sau:
  - Launch lên đủ 3 robot đúng pose trong YAML. Sửa pose trong YAML thì vị trí spawn đổi theo.
  - Teleop được `amr_1`, tay máy làm theo `joint_command`.
  - RViz hiển thị TF và scan của từng namespace.
  - YAML sai bị báo lỗi trước khi Isaac khởi động.

**Phase 2: Nội dung nhà máy và scale lên 8 robot** — *đang làm: xong phần không cần gói apt, ros2_control đã chuẩn bị; MoveIt và Nav2 chờ cài gói. Ghi chú trong `docs/phase2-notes.md`*
- Asset catalog lấy từ 3 nguồn:
  - Builtin parametric: kệ pallet, bàn làm việc, hàng rào an toàn, khối máy CNC, trạm sạc, băng tải tĩnh.
  - Props NVIDIA (pallet, thùng, xe nâng…) lấy về qua `fac-arena assets sync` rồi cache local.
  - USD/mesh riêng qua `file:`.
- Catalog lưu footprint 2D của từng asset (tính lúc sync), dùng cho validate và preview.
- 3 scenario mẫu để kiểm chứng framework: `logistics_demo`, `production_line_demo`, `assembly_cell_demo`.
- Profile `openarm_ridgeback` (mobile manipulator), ros2_control cho tay máy, sensor camera.
- Ví dụ Nav2 multi-robot và MoveIt để kiểm chứng interface. Đây chỉ là ví dụ, arena không phụ thuộc vào chúng. Nav2 dùng slam_toolbox, còn ví dụ MoveIt dùng so101 *(chốt khi bắt đầu Phase 2; auto-map vẫn nằm ở backlog)*.
- Đặt ngân sách sensor, đo hiệu năng 8 robot trên 50×30 m và ghi số liệu vào docs. *Kết quả: 8 AMR đạt RTF 1.39, đo lại trên 150×90 m sau khi nhân 3 vẫn đạt 1.38. Physics mặc định chạy CPU, vì GPU dynamics tốn thêm khoảng 5 ms/frame. Lidar raycast chỉ bắn tia khi sắp tới lượt scan. Camera render ở mọi frame (khoảng 10–13 ms/frame cho camera đầu tiên), nên scenario có `budget.rendered_sensors`.*
- *Thêm theo yêu cầu ngày 2026-12-23:* nhân 3 mặt bằng của 4 scenario mẫu. Object và robot giữ kích thước thật, mỗi cụm chức năng dời theo một khối. Chi tiết trong `docs/phase2-notes.md`.
- *[đã duyệt]* Preview/editor:
  - `fac-arena preview` vẽ PNG nhìn từ trên xuống (object, zone, spawn point, footprint), không cần mở Isaac.
  - Kéo object trong GUI Isaac rồi gọi service `/arena/export_layout` để ghi pose ngược lại vào `scenario.yaml`.

**Phase 3: Benchmark core**
- sim_control (reset/pause/step), publish `/arena/ground_truth` và `/arena/contacts`.
- Referee:
  - Metric: thời gian, số va chạm, quãng đường, số lần vào vùng keepout, thời gian đứng yên.
  - Vòng đời mỗi run: start → stop → reset.
  - Kết quả lưu ở `runs/<id>/{run_spec.json, report.json}`.
  - Chế độ deterministic: physics hz cố định, PhysX CPU, seed ghi vào report.
- *[đã duyệt]* Batch runner + leaderboard: `fac-arena batch --scenario … --robots … --agent-launch … --runs N --seeds …`.
  - Các run cùng scenario chỉ reset sim giữa các lần, không khởi động lại Isaac.
  - Kết quả gom ra CSV và một trang leaderboard HTML tĩnh.

**Phase 4: Nhà máy hoạt động và nhiệm vụ** *[đã duyệt]*
- Thiết bị hoạt động:
  - Băng tải chạy bằng PhysX surface velocity (port từ so101).
  - Cửa tự động dùng joint + trigger zone.
  - Máy có trạng thái busy/ready và cycle time.
  - Tất cả điều khiển và giám sát qua `/arena/equipment/<name>/…`.
- Người & xe, khai báo trong `actors:`:
  - Công nhân dùng IRA (`isaacsim.replicator.agent.core` + navmesh `omni.anim.navigation`, đã có trong extscache), có seed cố định.
  - Xe nâng/AGV chạy kinematic theo path. Cần spike xem `isaacsim.anim.robot` có dùng thay được không.
  - Collider kinematic để lidar nhìn thấy và referee tính được va chạm.
  - Thêm metric khoảng cách an toàn tối thiểu tới người.
- Task/mission, khai báo trong `tasks:`: trạm pick/drop, đơn vận chuyển, chuỗi lắp ráp. Task server phát nhiệm vụ (`fac_arena_interfaces/Task`), referee chấm hoàn thành và cộng điểm.

**Phase 5: Học máy**
- Isaac Lab (bản tương thích Isaac Sim 6, cài vào `~/env_isaac`, dùng venv riêng nếu xung đột):
  - `fac-arena export-cell` cắt một vùng của scenario ra USD.
  - Hai task template: AMR đi tới điểm đích trong cell kho, tay máy reach/pick tại workstation. Template dùng lại USD robot và gains đã cache.
  - Policy train xong được chạy ngược lại trong arena qua một ROS2 node để benchmark.
- *[đã duyệt]* Demo tay máy:
  - Teleop bằng `isaacsim.replicator.teleop`, ghi episode pick/place bằng `isaacsim.replicator.episode_recorder`.
  - `isaacsim.replicator.grasping` sinh grasp cho chi tiết máy.
  - Xuất dữ liệu theo format LeRobot.

**Phase 6: Hạ tầng** *[đã duyệt]*
- Docker: Ubuntu 24.04 + Jazzy + `isaacsim==6.0.0.1` giống máy hiện tại, NVIDIA Container Toolkit, mount cache asset và robot.
- CI: `scripts/ci.sh` chạy
  - unit test,
  - smoke test headless cho từng scenario: spawn OK, topic có data, reset OK,
  - đo RTF/FPS/VRAM bằng `isaacsim.benchmark.services`, cảnh báo khi vượt ngân sách.
  
  Có thể gắn script này vào self-hosted runner có GPU.

## Dùng lại từ project có sẵn
- `/home/pread/Projects/so101_env/src/so101_isaac/isaac/so101_table_scene.py`:
  - Khởi động SimulationApp và tự bắt SIGINT/SIGTERM (~L448–470), vì Kit teardown lâu hơn thời gian chờ 5 s của ros2 launch.
  - Bật `isaacsim.ros2.bridge` kèm thông báo lỗi rõ (~L488).
  - Graph joint/clock/TF (~L1368–1430) và graph camera (~L1299–1360).
  - Băng tải PhysX surface velocity (~L742).
  - Ghi chú: `World(backend='warp')` không step physics, nên dùng PhysX.
- `/home/pread/Projects/so101_env/src/so101_isaac/launch/so101_isaac.launch.py`: ExecuteProcess với `ISAAC_PYTHON`, launch arg cho pose, TimerAction.
- `/home/pread/Projects/so101_env/run_scene.sh`: setup env (RMW, ROS_DOMAIN_ID, fallback sang lib Jazzy đóng gói sẵn trong Isaac).
- `/home/pread/Projects/so101_env/convert_urdf_to_usd.sh`: `urdf_usd_converter --package` và patch convexDecomposition.
- `/home/pread/Projects/isaacsim-env-test/import_openarm.py`: `URDFImporterConfig`, gains theo regex, sửa vận tốc prismatic, xoá output cũ.
- `/home/pread/Projects/isaacsim-env-test/import_ridgeback.py` và `make_ridgeback_mecanum.py`: import base di động, thông số và roller mecanum.
- `/home/pread/Projects/so101_env/src/so101_isaac/test/run_integration.sh`: mẫu integration test headless.

## Verification
- **Unit** (pytest, Python hệ thống, không cần Isaac):
  - Validate toàn bộ file mẫu.
  - Chạy resolver trên các description thật:
    - `ridgeback_description`
    - `openarm_ridgeback_description` (phụ thuộc chéo package)
    - `openarm_description` (thiếu `zed_description`, phải báo lỗi rõ)
    - `so101_description`
    - `agvs_description` (catkin, `package://meshes`)
  - Validation pose: nằm ngoài hall, chồng object, spawn_point không tồn tại, tên trùng.
- **Import** (Isaac headless): import từng profile, lần chạy thứ hai phải lấy từ cache. Kiểm tra gains và vận tốc prismatic.
- **Integration headless** (theo mẫu `run_integration.sh`), launch `empty_hall` rồi kiểm tra:
  - `ros2 topic hz /amr_1/scan` và `/amr_1/odom` có data.
  - Gửi `cmd_vel` thì odom thay đổi. Gửi `joint_command` thì `joint_states` thay đổi.
  - Gọi `ResetSimulation` thì robot về pose trong YAML, lệch dưới 1 cm so với `/arena/ground_truth`.
- **Hiệu năng**: chạy scenario 8 robot, ghi RTF và VRAM. Mục tiêu **RTF ≥ 0.8** khi chạy headless với 8 AMR có lidar 2D raycast (đã chốt, spike d đo được 0.90).

## Rủi ro chính
- Spike d cho thấy VRAM không phải nút thắt (8 AMR + 8 RTX lidar dùng tối đa 4.0/8 GB). Nút thắt là thời gian frame: mỗi RTX lidar hoặc camera tốn khoảng 5 ms/frame. Cách xử lý: lidar raycast làm mặc định, mỗi scenario có ngân sách sensor RTX và actor riêng.
- Asset NVIDIA stream từ S3. Cách xử lý: cache local và pin version, dùng builtin khi offline.
- rclpy trong process Isaac đã kiểm chứng ở spike b. Điều kiện: gọi `rclpy.init` không có signal handler, trước khi bật sim_control.
- `topic_based_ros2_control` không có bản apt cho Jazzy. Cách xử lý: build từ source qua `.repos`.

## Backlog (chưa duyệt, bật lại được sau)
Procedural layout + randomization · auto map cho Nav2 (`isaacsim.asset.gen.omap`) · competition mode · fault/noise injection · dataset perception · MobilityGen · physics randomization · dashboard Foxglove.

## Sau khi duyệt
Bắt đầu Phase 0 rồi Phase 1 (MVP). Xong mỗi phase sẽ demo và chờ bạn xác nhận rồi mới sang phase tiếp theo.
