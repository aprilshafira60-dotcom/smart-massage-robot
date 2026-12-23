# Analisis Program Terdahulu — Smart Massage Machine

Tanggal analisis: 21 Oktober 2026
Sumber: `../Robot-ARM-Firmware-main/` dan `../ros2_ws/`

## 1. Gambaran sistem

```
                ┌──────────────── PC Ubuntu 24.04 + ROS 2 Jazzy ────────────────┐
RPLiDAR A1 ───► │ lidar_camera_fusion: scan → point cloud berwarna → body cloud │
Kamera C922 ──► │ massage_path_tool : gambar jalur pijat 2D → trajectories_3d   │
                │ massage_arm       : eksekusi pijat (lengan + gantry)          │
                └──────┬──────────────────────────────────────┬────────────────┘
          micro-ROS    │ /current_position, /target_position  │ serial 9600 (protokol AR4)
                       ▼                                      ▼
              ESP32 gantry XY (FastAccelStepper)     Teensy 4.1 lengan AR4 + HX711
```

## 2. Folder `Robot-ARM-Firmware-main` (PlatformIO, firmware)

| Bagian | Isi | Status |
|---|---|---|
| `src/main_67.cpp`, `main_67.1.cpp` | Firmware AR4 asli (Chris Annin), Teensy 4.1, ±6900 baris | Basis, dipakai HMI AR4 |
| `src/main_67.2_massage.cpp` | 6.7.1 + load cell HX711 (pin 34/35), perintah `FQ/FT/FK/FW/FL`, force stop di loop motor (flag `EF`) | Terbaru (15/10/26), env `teensy41_massage` |
| `src/limit.cpp` | Program tes 6 limit switch (pin 26–31) | Utilitas |
| `programnew/Program Gantry XY Fix.cpp` | Firmware ESP32 gantry XY via micro-ROS: 3 motor (X1, X2, Y), homing, E-stop GPIO 32, parameter disimpan di `Preferences`, topik `current_position`/`target_position` (`geometry_msgs/Point`) | Firmware gantry aktif |
| `control_arm_gantry/` | Koordinator arm+gantry C++ & Python (non-ROS), serial langsung, menu interaktif, laporan kinematika | Legacy, digantikan `massage_arm` |

Catatan: firmware AR4 **tidak membaca serial saat lengan bergerak**, jadi satu-satunya penghenti gerakan yang sedang berjalan adalah force stop di firmware + E-stop fisik.

## 3. Folder `ros2_ws` (ROS 2 Jazzy)

- `ros2_ws/src/ros_tutorials` — turtlesim, hanya latihan.
- `ros2_ws/scanner-system` — workspace utama (git: `github.com/azzamjhd/scanner-system`).

| Paket | Bahasa | Fungsi | Status |
|---|---|---|---|
| `lidar_camera_fusion` | C++/Python | `scan_assembler` (LiDAR + posisi gantry → cloud), `cloud_colorizer`, `body_preprocess` (RANSAC buang bidang kasur), `manual_segmentation`, `scan_cycle_node`, `scan_image_recorder` (panorama), `fusion_gui`/`fusion_tui`, `full_system.launch.py` | **Aktif** |
| `massage_path_tool` | Python (PyQt6) | GUI menandai titik/jalur pijat via homografi MediaPipe (u,v); CLI `path_translator` → `trajectories_3d.json`; `marker_publisher_node` untuk RViz | **Aktif** |
| `massage_arm` | Python | Eksekusi teknik `pressing`, `kneading`, `sweeping`, `kneading_path`; protokol AR4 serial; koordinasi gantry; batas gaya 15 N, `dry_run` default; simulasi gantry; 28 unit test (lulus) | **Baru, belum di-commit ke git** |
| `medical_scanner_pkg` | Python | `scanner_3d_node` + GUI PyQt5 lama | Legacy |
| `gantry_image_stitcher` | Python | Stitching panorama lama | Legacy |
| `massage_perception` | Python | MediaPipe pose → titik pijat | Eksperimental |
| `rplidar_ros` | C++ | Driver Slamtec (repo eksternal) | Dependensi |

### Alur data aktif
1. **Scan**: gantry menyapu tubuh → `/scanner/assembled_cloud` → `colored_cloud` → `body_cloud` → file `.pcd` + `stitched_*.png` + `manifest.json` di `~/ros2_scans/`.
2. **Authoring**: `massage_path_tool` memuat panorama → operator menggambar titik/jalur → `massage_session.json` (schema v2).
3. **Translasi**: `path_translator` (session + manifest + PCD) → `trajectories_3d.json` (frame `base_link`, meter).
4. **Eksekusi**: `massage_controller_node` membaca rencana YAML + trajectory → gerak gantry & lengan, monitor `/arm/force` dan `/safety/estop`.

## 4. Temuan / inkonsistensi yang perlu diperhatikan

1. **Dokumentasi tertinggal dari kode.** `CLAUDE.md`/`README.md`/`SPEC.md` masih menyebut gantry 1 sumbu (`/current_position` `Float32`, `STEPS_PER_MM = 80`, ±2000 mm), padahal firmware & node sekarang memakai gantry XY dengan `geometry_msgs/Point` (X maks 1650 mm, Y maks 590 mm). Contoh "Without hardware" di README (`ros2 topic pub ... Float32`) sudah tidak cocok.
2. **`SPEC.md` merencanakan web dashboard** (FastAPI + rosbridge), `path_generator_node`, `session_manager_node`, `safety_monitor_node`, pesan `MassagePath.msg`, dan profil pasien — **semuanya belum dibuat**. Spesifikasi juga menyebut lengan AR3, sedangkan implementasi memakai AR4.
3. **Parameter DH berbeda** antara `control_arm_gantry/robot_control_py.py` (d1 169.77, d4 222.63, d6 41) dan `massage_arm/config/ar4_robot_params.yaml` (160, 223.5, 46 — dari Buku PA Nauval). Harus dipastikan mana yang sesuai lengan fisik.
4. **`tool_frame` masih nol (TODO)** — panjang end-effector + load cell belum diukur; kalibrasi frame lengan↔gantry (`arm_mount_xyz_mm`, tanda sumbu) belum diverifikasi.
5. **Perubahan lokal belum di-commit**: paket `massage_arm/` (untracked) dan `full_system.launch.py` (`camera_device` → `/dev/video2`).
6. **Batas gaya tidak seragam**: SPEC menulis soft 35 N / hard 50 N, `massage_arm` memakai 15 N.
7. Sisa file: `manual_segmentation_node.py.bak_*`, `__pycache__`, `.pytest_cache`, port `COM9` (Windows) di `platformio.ini` padahal pengembangan di Linux.

## 5. Peluang untuk proyek akhir

- Melengkapi bagian yang belum dibangun di `SPEC.md` (dashboard web, manajemen sesi/pasien, safety monitor, pesan ROS kustom).
- Menyatukan alur scan → authoring → eksekusi menjadi satu aplikasi operator (saat ini tersebar di 3–4 GUI/CLI).
- Kalibrasi & validasi kinematika/frame lengan–gantry, serta kontrol gaya tertutup (closed-loop) memakai load cell.
- Deteksi gerakan pasien selama pemijatan (MediaPipe) sebagai fitur keselamatan.

## 6. Perbandingan `Robot-ARM-Firmware-main` dan `Robot-ARM-Firmware-program_v2` (3 November 2026)

| | `main` → `src/main_67.2_massage.cpp` (env `teensy41_massage`) | `program_v2` → `src/main_program.cpp` |
|---|---|---|
| Versi pada `HO` | `6.7.2-massage` | `6.7.1` |
| Gantry | ESP32 micro-ROS (terpisah) | J7 (X), J8 (Y1), J9 (Y2) di Teensy: step/dir 24/25, 33/36, 37/38; limit 12/32/13 |
| Load cell | HX711 baca langsung, `FQ/FT/FK/FW/FL`, balasan `FN…G…R…V…` | pustaka HX711 + EEPROM, `FQ/FT/FK/FC/FF/FM/FR/FP/FD/FE`, balasan `FZ,…` |
| Force stop saat ML/RJ | ada (flag `EF`) | **tidak ada** (alarm hanya di mode referensi / pengendali `MC`) |
| Pengendali pijat di firmware | tidak | `MC` (hibrid posisi/gaya PD, batas bawaan 5000 g) |
| Default MotDir/CalDir J1–J6 | stok AR4 (ditimpa `UP`) | stok AR4 (ditimpa `UP`) |
| Default steps/deg & DH | stok AR4 (ditimpa `UP`) | sudah sesuai lengan (PA Nauval) |
| E-stop | pin 39, interrupt LOW | pin 39, interrupt CHANGE |

File lain di v2 identik dengan `main`: `last_program1.cpp` = `main_67.cpp`, `last_program2.cpp` = `main_67.1.cpp`,
`limit_switch_test.cpp` = `limit.cpp`. Program `Blok Program Pijat Segmentasi Tubuh/*.ar4` (10 segmen, 210 pose)
memakai konvensi yang sama (Z ke atas, `Ry −175`, kontak Z=155, J7–J9 = 0). Menurut IK replika, semua terjangkau
kecuali beberapa pose tepi di Z=230 pada *Bokong Kanan* (17/21) dan *Lengan Kanan* (15/21).

**Keputusan:** gantry di mesin ini dikabel ke ESP32, jadi firmware yang dipakai adalah `main` (67.2_massage).
`smm_pijat` menolak mode kontak dengan firmware lain.
