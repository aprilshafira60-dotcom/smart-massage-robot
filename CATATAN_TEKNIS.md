# Catatan Teknis — Cara Kerja Smart Massage Machine

Cara menjalankan ada di [`README.md`](README.md); kegunaan setiap file ada di
[`CATATAN_STRUKTUR.md`](CATATAN_STRUKTUR.md). Dokumen ini menjelaskan **cara kerjanya**.

## 1. Arsitektur

```
                 ┌──────────────── GUI (smm_gui, PyQt5) ────────────────┐
                 │ Persiapan │ Scan │ Tubuh & Template │ Eksekusi │ E-STOP │
                 └──────┬──────────────────┬──────────────────┬──────────┘
          layanan /smm/scan/*     rencana plan_*.json     layanan /smm/massage/*
                        ▼                                     ▼
 RPLiDAR ─/scan──► smm_scanner ──► sesi scan ──►  smm_massage (koordinator)
 kamera ─/image_raw─►  │  (cloud, model tubuh,       │  segmen ML pendek ──► Teensy AR4
                       │   panorama)                 │  /target_position ──► ESP32 gantry
 ESP32 ─/current_position────────────────────────────┘  ◄── /arm/force (HX711), /safety/estop
```

Bagian `smm_pijat/core/` tidak bergantung pada ROS, sehingga semua algoritma bisa diuji dengan pytest.

### Topik dan layanan utama

| Nama | Jenis | Dari → ke | Isi |
|---|---|---|---|
| `/current_position` | `geometry_msgs/Point` | ESP32 → PC | x, y gantry (mm); z = 1 saat E-stop gantry |
| `/target_position` | `geometry_msgs/Point` | PC → ESP32 | target gantry (mm), dibatasi firmware |
| `/speed`, `/acceleration` | `std_msgs/Float32` | PC → ESP32 | kecepatan (mm/s) dan akselerasi (mm/s²) |
| `/calibrate` | `std_msgs/Bool` | PC → ESP32 | `true` = homing ke limit switch |
| `/scan` | `sensor_msgs/LaserScan` | LiDAR → scanner | profil melintang tubuh |
| `/arm/force` | `std_msgs/Float32` | massage → GUI | gaya load cell (N) |
| `/safety/estop` | `std_msgs/Bool` | GUI → semua | `true` = hentikan sesi |
| `/smm/scan/*` | layanan `Trigger` | GUI → scanner | start, stop, cancel; `/smm/gantry/home` |
| `/smm/massage/*` | layanan `Trigger` | GUI → massage | load, start, pause, resume, abort |
| `/smm/arm/*` | layanan `Trigger` | GUI → massage | connect, calibrate, tare, park |

## 2. Gerak lengan + gantry bersamaan

Firmware AR4 **tidak membaca serial selama lengan bergerak**. Karena itu koordinator mengirim gerakan
lurus (`ML`) yang **pendek-pendek** sementara gantry berjalan kontinu. Sebelum setiap segmen:

1. baca `/current_position` gantry,
2. prediksi posisi gantry `g + v·lead_s`,
3. ubah target jalur (koordinat dunia) ke koordinat lengan (`ArmMount.world_to_arm`).

Dengan cara ini ujung tool tetap berada di jalur tubuh walaupun dasar lengan ikut bergerak.

| mode langkah | perilaku |
|---|---|
| `arm_only` | gantry membawa lengan ke area, berhenti, lalu lengan memijat |
| `simultaneous` | gantry berjalan pelan sepanjang jalur panjang (mis. bahu → pinggul), lengan menjaga kontak |
| `auto` | `arm_only` bila jalur muat di ruang kerja lengan, selain itu `simultaneous` |

Firmware ESP32 menggerakkan X dan Y **sendiri-sendiri** (tanpa interpolasi linear). Sumbu yang jaraknya
lebih pendek berhenti lebih dulu.

## 3. Kinematika lengan (IK dan FK)

Pada lengan sungguhan **keduanya dihitung di firmware Teensy**:

| Arah | Di mana | Fungsi firmware |
|---|---|---|
| target Kartesius → sudut joint → langkah motor | Teensy | `SolveInverseKinematics` (perintah `ML` / `MJ`) |
| langkah motor / encoder → sudut joint → XYZ | Teensy | `updatePos` + `SolveFowardKinematics` |
| koordinat kasur ↔ koordinat dasar lengan | PC | `ArmMount.world_to_arm` / `arm_to_world` |

- Firmware memakai **Modified DH (Craig)**: `RotX(α)·TransX(a)·RotZ(θ+q)·TransZ(d)` per joint, lalu tool frame.
- Orientasi dikirim sebagai **vektor rotasi**; label "Rz Ry Rx" di protokol hanya nama.
- `ML` menginterpolasi pose secara linear, jadi perubahan orientasi besar memakai `MJ`. Koordinator memakai
  `MJ` sekali ke "pose siap" di awal sesi.
- `core/kinematics.py` adalah replika FK/IK firmware di Python, dipakai simulator lengan dan tampilan GUI.
  Validasi: 145 dari 147 pose program pijat peneliti terdahulu terjangkau (`test_kinematics.py`).

### Pemasangan lengan (diturunkan dari program peneliti, BELUM diukur)

Sumbu Z lengan menghadap ke atas (Z 230 = aman, Z 155 = kontak kulit), tool menghadap bawah (`Ry -175`),
tulang belakang di X lengan ±344 mm, sapuan sepanjang Y lengan. Jadi lengan berdiri di samping tubuh.
`hardware.yaml` memakai `mount_rpy_deg: [0, 0, -90]` dan `mount_xyz_mm: [0, 99, 45]`.
**Tinggi, sisi kiri/kanan, dan tanda arah harus diukur di mesin.**

Dengan tool menghadap bawah, lengan hanya bisa naik sampai Z≈260 mm (frame lengan), sekitar 100 mm di atas
kulit. Karena itu `dry_run_clearance_mm` = 40 dan `transit_clearance_mm` = 25.

## 4. Model tubuh dan landmark

Sumbu dunia (`base_link`): X = arah gantry, sepanjang tubuh; Y = melintang; Z = ke atas; z = 0 ≈ permukaan kasur.

1. LiDAR + posisi gantry → titik 3D (`assembler.py`).
2. Bidang kasur dicari dengan RANSAC, lalu dibuat height map dan mask tubuh (`body_model.py`).
3. Landmark dicari dari profil lebar dan tinggi tubuh di jendela antropometri (Drillis & Contini):
   ujung kepala, leher, bahu, pinggang, pinggul, lutut, pergelangan kaki, ujung kaki.

- Jendela X hanya 0–1650 mm, padahal tubuh dewasa ±1700 mm. Kalau satu ujung terpotong, landmark dihitung
  dari ujung yang utuh dan GUI menampilkan peringatan.
- Arah kepala dideteksi otomatis, bisa dipaksa lewat `body.head_at` atau tombol **Balik arah kepala**.
- Garis landmark di GUI bisa digeser dengan mouse; rencana dibuat ulang otomatis.

## 5. Template pijat

Template **tidak berisi koordinat milimeter**. Posisinya relatif terhadap landmark, jadi otomatis
menyesuaikan tinggi dan lebar setiap pasien:

```yaml
name: Pinggang
defaults: {depth_mm: 6, contact_speed_mm_s: 8}
steps:
  - name: Tekan titik lumbal
    technique: pressing          # pressing | kneading | sweeping | kneading_path
    points:
      - {at: waist, lateral_mm: 45, label: BL23}                # di garis pinggang, 45 mm dari tulang belakang
      - {segment: [waist, hip], s: 0.35, lateral_mm: 45, label: BL25}
    mirror: true                 # juga di sisi lain tulang belakang
    cycles: 3
    hold_s: 2.5
  - name: Urut paravertebral
    technique: sweeping
    path: {segment: [shoulder, hip], from: 0.05, to: 0.92, lateral_mm: 45}
    mirror: true
    passes: 3
    mode: auto
```

- `segment: [a, b]` + `s`: posisi di antara dua landmark (0..1). `at`: tepat di landmark; `along_mm` menggeser ke arah kaki.
- `lateral_mm` (+ = sisi **kiri** pasien) atau `lateral_ratio` (pecahan setengah lebar tubuh).
  `lateral_mm: [40, 140]` membuat jalur melintang.
- Kunci yang salah ketik **ditolak**. Batas aman (kedalaman, kecepatan kontak, gaya) dicek saat template dimuat.

Template baru: tambahkan file `.yaml` di `src/smm_pijat/config/templates/`, lalu klik **Muat ulang template**
(dengan `--symlink-install`) atau `colcon build`.

## 6. Gantry: homing, sumbu Y, kalibrasi

Firmware: [`firmware/gantry_esp32/src/main.cpp`](firmware/gantry_esp32/src/main.cpp)
("Program Gantry XY Fix" + perbaikan sumbu Y).

**Homing** (`/calibrate`): X lalu Y bergerak cepat ke limit switch, mundur `calibration_backoff_mm` (5 mm),
lalu mendekat pelan (2 mm/s). Setelah switch tersentuh, posisi = (min + offset) = (0, 0).
Pencarian sejauh `calibration_search_mm` (bawaan 2000 mm).

**Status homing di GUI.** Firmware hanya mengirim E-stop di `/current_position.z` (0/1), tanpa status homing.
GUI menyimpulkannya sendiri (`HomingTracker` di `hardware/gantry.py`) dari perintah `/calibrate` dan gerak posisi:
- **OK** bila gantry berhenti tepat di home;
- **GAGAL** bila berhenti di tempat lain (switch tidak ditemukan, E-stop) atau tidak bergerak sama sekali;
- **BELUM** bila ESP32 restart (posisi melompat ke 0): homing lagi.

Kode PC juga mendukung firmware yang mengirim **bit status** di `z` (homed, homing, gagal, switch X1/X2/Y);
bila bit itu ada, scan dan pijat ditolak sebelum homing berhasil.

**Perbaikan sumbu Y** (Y ulir, 320 pulsa/mm; X 32 pulsa/mm):
- Kecepatan dan akselerasi Y dibatasi parameter ESP32 `max_speed_y_mm_s` (bawaan 10) dan
  `max_acceleration_y_mm_s2` (bawaan 50), juga saat homing. Tanpa batas ini Y bisa macet (motor berdengung).
  Ubah tanpa upload ulang: `ros2 param set /gantry_controller max_speed_y_mm_s 5.0`.
  Samakan `gantry.max_speed_y_mm_s` di `hardware.yaml`.
- Limit switch yang tertekan hanya menghentikan gerak **ke arah** switch, sehingga sumbu bisa lepas dari switch.
- Homing: sumbu yang berhenti karena switch-nya sendiri (masih debounce) tidak dianggap gagal.

**Parameter ESP32** (tersimpan di flash/NVS, dibaca GUI tab *Kalibrasi gantry*): `full_steps_per_mm_x/y`,
`microsteps_x/y`, `min/max_x_mm`, `min/max_y_mm`, `speed_mm_s`, `acceleration_mm_s2`, `calibration_*`,
`invert_*_dir`, `enable_homing`, `enable_estop_monitor`, `max_speed_y_mm_s`, `max_acceleration_y_mm_s2`.

**Kalibrasi gantry** (tab *Kalibrasi gantry*, sekali sebelum gerak hybrid):
1. **Baca parameter ESP32.** Bila batas berbeda dengan `hardware.yaml`, klik **Samakan batas** (Y = 0..490 mm).
2. **Skala mm:** **Gerak uji** (100 mm), ukur jarak sebenarnya, **Hitung & simpan skala**. Ulangi untuk X dan Y.
3. **Homing gantry** lagi.

**Koneksi micro-ROS.** Firmware hanya menyambung ke agent **saat boot**. Karena itu `hardware.launch.py`
me-reboot ESP32 lewat USB tepat sebelum agent jalan (`mcu_reset:=true`). `gantry_params.meta` menaikkan batas
micro-ROS (8 subscriber, 8 service) yang dibutuhkan server parameter firmware.

## 7. Lengan: firmware, E-stop, kalibrasi limit switch

Firmware: [`firmware/arm_teensy`](firmware/arm_teensy), versi `6.7.2-massage` = AR4 6.7.1 + load cell HX711
(perintah `FQ`, `FT`, `FK`, `FW`, `FL`) + **force stop di dalam loop motor** (flag `EF`) + E-stop NC.

- Software memeriksa balasan `HO`. Bila firmware bukan `6.7.2-massage` (`arm.required_firmware`), atau load cell
  tidak aktif / belum dikalibrasi, **mode kontak ditolak**.
- Simulasi bisa meniru firmware lain: `ros2 run smm_pijat massage --ros-args -p simulate_arm:=true -p sim_firmware:=6.7.1`.
- **E-stop lengan berkabel NC**: dilepas = pin 39 LOW, ditekan atau kabel lepas = HIGH. Selama E-stop aktif,
  perintah gerak ditolak (flag `EB`); HO/RP/UP/load cell tetap dijawab.
- **Abort** dan E-stop juga membatalkan penantian PC terhadap balasan Teensy (koneksi, kalibrasi, parkir, tare),
  sehingga status "lengan sedang sibuk" langsung lepas.

### Kalibrasi limit switch lengan (WAJIB dibaca)

`config/ar4_robot_params.yaml` dikirim ke Teensy (perintah `UP`) setiap kali lengan terhubung dan menimpa
setelan Teensy. Nilainya harus sama dengan konfigurasi HMI AR4 peneliti terdahulu (`ARconfig.json`).

Saat kalibrasi, firmware memutar tiap joint ke arah `DIR = HIGH jika cal_dir == motor_dir, selain itu LOW`
sampai limit switch-nya tertekan (pin 26–31, HIGH = tertekan). **Jika arahnya salah, joint berputar terus
sampai menabrak batas mekanis.**

| Joint | motor_dir | cal_dir | DIR saat cari switch | offset | tahap |
|---|---|---|---|---|---|
| J1 | 1 | 0 | LOW | 0° | 1 |
| J2 | 1 | 0 | LOW | 15° | 1 |
| J3 | 0 | 1 | LOW | 15° | 1 |
| J4 | 0 | 0 | HIGH | 11,5° | 2 |
| J5 | 1 | 0 | LOW | 90° | 2 |
| J6 | 0 | 1 | LOW | 0° | 2 |

Prosedur (tangan selalu di E-stop fisik):
1. Uji sensor dengan env `teensy41_limit_test`: tekan tiap switch, pastikan `SWn [PRESSED]` sesuai joint-nya.
2. Upload ulang `teensy41_massage`, hubungkan lengan.
3. Tab **Persiapan**: klik **J1** … **J6** satu per satu. Joint harus bergerak **menuju** switch-nya;
   kalau menjauh, tekan E-stop.
4. Setelah keenamnya benar, ubah `calibration.verified: true` di `ar4_robot_params.yaml`. Baru setelah itu
   **Kalibrasi semua joint (2 tahap)** bisa dipakai.
5. Setelah perbaikan mekanis, ulangi langkah 3.

## 8. Nilai yang HARUS diukur di mesin

- `ar4_robot_params.yaml → tool_frame`: z = 65 mm dari HMI; ukur ulang bila kepala pijat diganti.
- `arm.mount_xyz_mm` / `mount_rpy_deg` / `gantry_*_sign`: tinggi, sisi, dan arah pemasangan lengan.
- `lidar.follows_gantry_y`, `camera.follows_gantry_y`: apakah sensor ikut kereta Y.
- `arm.park_joints_deg`: pastikan lengan parkir tidak menghalangi LiDAR/kamera.
- Arah sumbu kamera (`camera.u_axis`, `v_axis`): cek dengan scan benda berpola.
- Load cell: `scale_counts_per_gram` di `ar4_robot_params.yaml`.

## 9. Catatan teknis lain

- **Bug dari program lama yang diperbaiki:** di mode simultan, saat gantry sudah "tiba" (dalam toleransi
  1,5 mm), fraksi jalur dihitung dari posisi terukur (mis. 0,999 < 1), sehingga loop berputar sampai batas
  waktu dan sesi di-abort. Test regresi: `test_simultaneous_finishes_when_gantry_stops_within_tolerance`.
- Gambar kamera (±900 kB) dibaca dengan QoS **reliable**, sama dengan `v4l2_camera`; dengan *best effort*
  sebagian besar frame hilang.
- TF sensor (`base_link → gantry_link → lidar_link, camera_optical_frame`) dipublikasikan dari `hardware.yaml`,
  bukan URDF terpisah, sehingga nilai mount hanya ada di satu tempat.
- Inti software tidak memakai OpenCV; undistorsi dan panorama memakai numpy/scipy.
- LiDAR dan ESP32 sama-sama chip CP2102 dengan nomor seri sama, jadi port dibedakan lewat
  `/dev/serial/by-path/` (port USB fisik), bukan by-id.
