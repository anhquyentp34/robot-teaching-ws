# Quy trình minh họa: từ CAD → mô hình robot đang dùng

Ubuntu 20.04 · ROS Noetic · package `robot_thi_nghiem_description`.

---

## Sơ đồ tổng quan

```text
  [SolidWorks / CAD]
           │  xuất URDF + mesh STL
           ▼
  urdf/robot_thi_nghiem.urdf          ← bản CAD gốc (commit)
  meshes/base_link_*.stl             ← hình học (Git LFS)
           │
           │  python3 scripts/build_gazebo_urdf.py --all
           │  (setup_noetic.sh cũng gọi bước này)
           ▼
  ┌────────────────────────────────────────────────────┐
  │  Stage 1  CAD + caster (passive)                  │
  │    robot_thi_nghiem_gazebo_stage1.{urdf,sdf}       │
  │    → xem model, chưa /cmd_vel                      │
  ├────────────────────────────────────────────────────┤
  │  Stage 2  + diff-drive plugin (odom, /cmd_vel)     │
  │    robot_thi_nghiem_gazebo_stage2.{urdf,sdf}       │
  │    → teleop, odometry                              │
  ├────────────────────────────────────────────────────┤
  │  Stage 3  + lidar C1 + camera D436                │
  │    robot_thi_nghiem_gazebo_stage3.{urdf,sdf}       │
  │    (+ copy → robot_thi_nghiem_gazebo.{urdf,sdf})   │
  │    → mapping / navigation (bài 4–5)                │
  └────────────────────────────────────────────────────┘
           │
           ▼
  ./scripts/run_stage.sh 1|2|3
  → Gazebo spawn SDF + RViz đọc URDF (cùng stage)
```

**Ý chính:** CAD chỉ mô tả hình học. Script build **bổ sung** khớp caster, plugin Gazebo (động cơ, lidar, camera) rồi mới thành robot mô phỏng đang chạy.

---

## Các file quan trọng

| Vai trò | Đường dẫn |
|---------|-----------|
| CAD gốc | `src/robot_thi_nghiem_description/urdf/robot_thi_nghiem.urdf` |
| Mesh | `src/robot_thi_nghiem_description/meshes/*.stl` |
| Script chuyển đổi | `src/robot_thi_nghiem_description/scripts/build_gazebo_urdf.py` |
| Stage 1 / 2 / 3 | `…/urdf/robot_thi_nghiem_gazebo_stage{1,2,3}.{urdf,sdf}` |
| Chạy mô phỏng | `./scripts/run_stage.sh <1\|2\|3>` |

File `*_gazebo_stage*` **không commit** (gitignore) — mỗi máy sinh lại bằng script / `setup_noetic.sh`.

---

## Minh họa từng bước (trên lớp)

### Bước A — Xem bản CAD gốc (chỉ hình học)

```bash
cd ~/robot-teaching-ws && source env.sh

# Mở URDF CAD trong RViz (không Gazebo) — tùy chọn:
roslaunch robot_thi_nghiem_description gazebo.launch stage:=1 gui:=false use_rviz:=true start_teleop:=false
# Hoặc đơn giản chạy stage 1 (đã là CAD + caster sau build):
./scripts/run_stage.sh 1
```

**Nói với học viên:** đây là mesh từ CAD; caster đã được tách khớp để xoay; **chưa** có động cơ / lidar plugin.

### Bước B — Sinh lại 3 stage từ CAD (cho thấy “pipeline”)

```bash
cd ~/robot-teaching-ws && source env.sh

# Từ CAD → ghi 3 bộ URDF+SDF (+ bản encoder stage 3)
python3 src/robot_thi_nghiem_description/scripts/build_gazebo_urdf.py --all

# Kiểm tra file vừa tạo
ls -la src/robot_thi_nghiem_description/urdf/robot_thi_nghiem_gazebo_stage*.{urdf,sdf}
```

**Stage thêm gì:**

| Stage | Thêm so với CAD |
|-------|-----------------|
| 1 | Caster passive (swivel + bánh phụ) |
| 2 | Plugin diff-drive → `/cmd_vel`, `/odom`, TF `odom→base_link` |
| 3 | Plugin lidar → `/scan`; camera depth → `/camera/...` |

### Bước C — Chạy lần lượt 3 stage (minh họa “robot đang dùng”)

```bash
# Terminal mới mỗi lần (hoặc Ctrl+C rồi chạy tiếp)

./scripts/run_stage.sh 1
# Quan sát: model đứng yên, teleop không có / không dùng được

./scripts/run_stage.sh 2
# Quan sát: WASD → robot chạy, /odom đổi

./scripts/run_stage.sh 3 --world lab_arena
# Quan sát: LaserScan trên RViz, camera; sân lab
```

### Bước D — (Tuỳ chọn) Demo tự động bằng script

```bash
./scripts/demo_cad_to_robot.sh
# In sơ đồ + rebuild --all + gợi ý lệnh chạy stage 1→3
```

---

## Liên hệ bài lab

| Bài lab | Stage / file đang dùng |
|---------|-------------------------|
| Bài 1 | Stage 1 |
| Bài 2 | Stage 2 |
| Bài 3–5 | Stage 3 (+ world `lab_arena` / `lab_arena_obstacles`) |

Mapping & navigation **không** đọc CAD trực tiếp — chúng dùng robot **stage 3** đã gắn `/scan` và `/odom`.

---

## Lưu ý giảng dạy

1. **URDF** → RViz / `robot_state_publisher` (TF, màu mesh).  
2. **SDF** → Gazebo spawn (plugin vật lý + cảm biến; màu ambient/diffuse giữ từ URDF).  
3. Vị trí lidar/camera trong script là **giả định từ bbox CAD** (chưa STEP gá) — ghi rõ khi hỏi “số đo thực”.  
4. Đổi CAD: thay `robot_thi_nghiem.urdf` + mesh → chạy lại `build_gazebo_urdf.py --all` → `run_stage.sh`.  
5. **Camera:**  
   - **Sim (mặc định stage 3):** plugin Gazebo PAL `librealsense_gazebo_plugin.so` → topic `/camera/color/...`, `/camera/depth/...` (không còn openni). Cần `catkin_make` gói `realsense_gazebo_plugin` trong workspace.  
   - **USB thật:** `./scripts/run_realsense.sh` hoặc `./scripts/run_stage.sh 3 --use-realsense` (model `*_realsense`). D436 cần librealsense ≥ 2.57.7; apt Noetic thường 2.50 (ổn D435/D435i).
