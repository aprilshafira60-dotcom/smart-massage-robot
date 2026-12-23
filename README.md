# Smart Massage Machine

Proyek akhir: robot pijat otomatis dengan **gantry XY** dan **lengan AR4**, dikendalikan dengan
**ROS 2 Jazzy (Python)**, **ESP32** (gantry) dan **Teensy 4.1** (lengan).

Alurnya:

1. **Scan** tubuh pasien yang tengkurap dengan LiDAR RPLiDAR A1 (dan kamera C922 untuk foto panorama)
   yang dibawa kereta gantry.
2. Dari hasil scan dibuat **model tubuh** dengan landmark (leher, bahu, pinggang, pinggul, lutut, pergelangan kaki).
3. **Template pijat** (pressing, kneading, sweeping) ditempatkan otomatis sesuai bentuk tubuh pasien.
4. **Lengan AR4 dan gantry bergerak bersamaan** menjalankan rencana pijat, dengan batas gaya dari load cell.
5. Semua dioperasikan dari **GUI** (PyQt5).

Dokumen lain di repo ini:

| Dokumen | Isi |
|---|---|
| [`CATATAN_STRUKTUR.md`](CATATAN_STRUKTUR.md) | Struktur folder dan kegunaan **setiap program** |
| [`CATATAN_TEKNIS.md`](CATATAN_TEKNIS.md) | Cara kerja: arsitektur, kinematika, template, homing, kalibrasi detail |
| [`ANALISIS_PROGRAM_TERDAHULU.md`](ANALISIS_PROGRAM_TERDAHULU.md) | Analisis program peneliti sebelumnya |

## Letak program yang menjalankan robot

```
firmware/                          program di mikrokontroler (di-upload sekali)
├── gantry_esp32/src/main.cpp      menggerakkan gantry X/Y (ESP32)
└── arm_teensy/src/main_67.2_massage.cpp   menggerakkan lengan AR4 + load cell (Teensy)
src/smm_pijat/                     program di PC (ROS 2, Python)
├── launch/hardware.launch.py      ← TITIK MULAI di mesin: menyalakan semua program di bawah
├── launch/sim.launch.py           ← titik mulai simulasi (tanpa hardware)
├── config/hardware.yaml           pengaturan mesin (port, batas gantry, batas aman)
├── config/templates/*.yaml        gerakan pijat
└── smm_pijat/
    ├── gui/main_window.py         GUI operator (tombol scan, mulai pijat, E-STOP)
    ├── nodes/scanner_node.py      menjalankan scan tubuh (gantry + LiDAR)
    ├── nodes/massage_node.py      menjalankan pijat: lengan + gantry
    ├── core/motion/coordinator.py inti gerakan pijat lengan + gantry bersamaan
    ├── hardware/ar4_client.py     kirim perintah ke lengan (Teensy) lewat USB
    └── nodes/ros_common.py        kirim perintah ke gantry (ESP32) lewat ROS (RosGantry)
```

Alur saat robot dijalankan: `hardware.launch.py` → GUI → `scanner_node.py` (scan) →
`massage_node.py` → `coordinator.py` → lengan (`ar4_client.py` → firmware Teensy) dan gantry
(`RosGantry` → firmware ESP32). Kegunaan setiap file lainnya: [`CATATAN_STRUKTUR.md`](CATATAN_STRUKTUR.md).

---

## 1. Perangkat

| Perangkat | Firmware / driver | Koneksi |
|---|---|---|
| Lengan AR4 (Teensy 4.1) + load cell HX711 | [`firmware/arm_teensy`](firmware/arm_teensy) (6.7.2-massage) | USB serial `/dev/serial/by-id/usb-Teensyduino_…` (atau `/dev/ttyACM0`) @ 9600 |
| Gantry XY (ESP32) | [`firmware/gantry_esp32`](firmware/gantry_esp32) (micro-ROS) | USB serial @ 115200, dicari otomatis |
| RPLiDAR A1 | `rplidar_ros` | USB serial, dicari otomatis |
| Kamera Logitech C922 (opsional) | `v4l2_camera` | USB, dicari lewat nama |

Semua pengaturan mesin (port, batas gantry, posisi sensor, pemasangan lengan, batas aman) ada di **satu file**:
[`src/smm_pijat/config/hardware.yaml`](src/smm_pijat/config/hardware.yaml).

---

## 2. Instalasi

Dibutuhkan **Ubuntu 24.04 + ROS 2 Jazzy**.

```bash
sudo apt install python3-numpy python3-scipy python3-yaml python3-serial python3-pil \
     python3-pyqt5 python3-pyqtgraph python3-pytest python3-colcon-common-extensions \
     ros-jazzy-v4l2-camera ros-jazzy-rplidar-ros
sudo usermod -aG dialout $USER        # akses port USB serial (logout/login sesudahnya)
```

Untuk mesin sungguhan saja (simulasi tidak butuh):

- **micro-ROS agent** (penghubung ESP32 gantry ke ROS 2), dibangun dari source sekali:
  ```bash
  mkdir -p ~/microros_ws/src && cd ~/microros_ws
  git clone -b jazzy https://github.com/micro-ROS/micro_ros_setup.git src/micro_ros_setup
  source /opt/ros/jazzy/setup.bash
  rosdep update && rosdep install --from-paths src --ignore-src -y
  colcon build && source install/local_setup.bash
  ros2 run micro_ros_setup create_agent_ws.sh && ros2 run micro_ros_setup build_agent.sh
  ```
  Setelah itu `source ~/microros_ws/install/local_setup.bash` sebelum menjalankan launch hardware.
- **rplidar_ros**: paket apt di atas sudah cukup. Di mesin pengembangan dipakai `rplidar_ros` yang dibangun
  di workspace terpisah (dengan patch sudut A1); source workspace itu sebelum workspace ini.
- **PlatformIO Core** (`pio`) untuk upload firmware:
  [panduan instalasi](https://docs.platformio.org/en/latest/core/installation/).

## 3. Build

Repo ini sekaligus workspace colcon (paket ada di `src/`):

```bash
git clone https://github.com/aprilshafira60-dotcom/smart-massage-robot.git ~/smm_ws
cd ~/smm_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

Dengan `--symlink-install`, perubahan file Python dan `config/` langsung berlaku tanpa build ulang.
Build ulang hanya perlu bila menambah file baru (misalnya template atau program baru).

---

## 4. Menjalankan simulasi (tanpa hardware)

```bash
source /opt/ros/jazzy/setup.bash && source ~/smm_ws/install/setup.bash
ros2 launch smm_pijat sim.launch.py               # gantry, LiDAR, kamera, lengan simulasi + GUI
ros2 launch smm_pijat sim.launch.py rviz:=true    # + RViz
```

Argumen: `gui:=false`, `rviz:=true`, `head_x_mm:=1700` (posisi kepala pasien simulasi),
`sim_time_scale:=1.0` (lengan simulasi secepat aslinya; bawaan 0.3 = lebih cepat).

Yang disimulasikan: gantry (meniru firmware ESP32, termasuk urutan homing), LiDAR dan kamera yang
"melihat" tubuh sintetis tengkurap, serta lengan AR4 dengan kinematika firmware Teensy.
Langkah di GUI sama persis dengan mesin sungguhan (lihat bagian 7).

---

## 5. Upload firmware

Lakukan sekali, atau setiap kali firmware diubah. **Hentikan launch dulu** supaya port serial bebas.

**Gantry (ESP32):**
```bash
cd ~/smm_ws/firmware/gantry_esp32
pio run -e esp32dev -t upload --upload-port /dev/ttyUSB0
```
Build pertama mengunduh dan membangun micro-ROS (bisa 10–20 menit). Port ESP32 bisa dicek dengan
`ls -l /dev/serial/by-path/`. LiDAR juga chip CP2102: jangan sampai tertukar.

**Lengan (Teensy 4.1):**
```bash
cd ~/smm_ws/firmware/arm_teensy
pio run -e teensy41_massage -t upload --upload-port /dev/ttyACM0
```
- `teensy41_massage_no`: untuk tombol E-stop berkabel NO (AR4 standar). Mesin ini berkabel NC.
- `teensy41_limit_test`: program uji limit switch J1–J6 lewat Serial Monitor (lengan tidak bergerak).

---

## 6. Menjalankan dengan hardware

```bash
source /opt/ros/jazzy/setup.bash
source ~/microros_ws/install/local_setup.bash         # micro-ROS agent
source <workspace rplidar_ros>/install/setup.bash     # hanya jika rplidar_ros tidak dari apt
source ~/smm_ws/install/setup.bash
ros2 launch smm_pijat hardware.launch.py
```

Saat mulai, launch mencetak port yang dipakai. Perangkat yang tidak ditemukan ditandai **TIDAK ADA**.

| Argumen | Bawaan | Fungsi |
|---|---|---|
| `mcu_port` | `auto` | Port ESP32. `auto` = port USB-serial yang bukan LiDAR |
| `lidar_port` | `auto` | Port LiDAR. `auto` = port yang menjawab sebagai RPLIDAR |
| `lidar` / `camera` / `gui` | `true` | Matikan bagian tertentu, misal `camera:=false` |
| `camera_device` | `auto` | Kamera dicari lewat nama USB "C922"; webcam laptop tidak pernah dipakai |
| `mcu_reset` | `true` | Reboot ESP32 lewat USB tepat sebelum micro-ROS agent jalan |
| `config_file` | (terpasang) | Pakai `hardware.yaml` lain |

Contoh port manual: `ros2 launch smm_pijat hardware.launch.py mcu_port:=/dev/ttyUSB0 lidar_port:=/dev/ttyUSB1`.

Lengan (Teensy) disambungkan dari GUI lewat tombol **Hubungkan lengan**. Port-nya ada di `hardware.yaml`
(`arm.port`). Di mesin ini dipakai nama tetap `/dev/serial/by-id/usb-Teensyduino_USB_Serial_18631670-if00`,
yang tidak berubah saat USB dicabut-pasang (beda dengan `/dev/ttyACM0`/`ttyACM1`). Angka di nama itu adalah
nomor seri Teensy, jadi untuk Teensy lain cek namanya dengan `ls -l /dev/serial/by-id` lalu ganti `arm.port`.

### Urutan pertama kali di mesin

Tangan selalu di dekat **E-stop fisik**.

1. **Upload firmware** gantry dan lengan (bagian 5).
2. **Cek lengan tanpa gerak:** E-stop dilepas → **Hubungkan lengan** harus menampilkan firmware `6.7.2-massage`.
3. **Kalibrasi limit switch lengan per joint** (J1 … J6 satu per satu, tab *Persiapan*). Setiap joint harus
   bergerak **menuju** switch-nya. Setelah keenamnya benar, ubah `calibration.verified: true` di
   `config/ar4_robot_params.yaml`. Detail: `CATATAN_TEKNIS.md`.
4. **Gantry:** di tab *Kalibrasi gantry*, klik **Baca parameter ESP32** lalu **Samakan batas**. Coba
   **Gerakkan X saja** / **Gerakkan Y saja** dengan kecepatan kecil (5 mm/s), lalu **Homing gantry**.
5. **Skala mm gantry:** tab *Kalibrasi gantry* → **Gerak uji**, ukur dengan meteran, **Hitung & simpan skala**.
6. **Load cell:** kalibrasi sekali, salin `scale_counts_per_gram` ke `config/ar4_robot_params.yaml`.
7. **Dry-run** (bawaan): ujung tool harus berhenti tepat 50 mm di atas titik target. Kalau meleset,
   perbaiki `arm.mount_xyz_mm` / `mount_rpy_deg` di `hardware.yaml`.
8. Baru setelah itu **kontak nyata**, mulai dengan manekin dan kedalaman kecil.

---

## 7. Pemakaian GUI (setiap sesi)

1. **Persiapan:** **Hubungkan lengan**, **Homing gantry**, cek LiDAR live. Parkir lengan sebelum scan.
2. **Scan:** atur rentang X dan kecepatan → **Mulai scan**. Pasien tengkurap dan diam.
   Sesi tersimpan otomatis di `~/smm_data/sesi/<tanggal_jam>/` dan langsung dimuat.
3. **Tubuh & Template:** periksa landmark (garis bisa digeser dengan mouse), centang template →
   **Buat rencana dari template** → **Simpan rencana dan kirim ke robot**.
4. **Eksekusi:** pilih dry-run (bawaan) atau mode kontak (perlu konfirmasi) → **Mulai**.
   **Jeda / Lanjut / Abort** tersedia selama sesi berjalan.
5. **E-STOP** (merah) menghentikan sesi kapan saja. E-stop fisik tetap pengaman utama.

Log setiap sesi pijat disimpan di `~/smm_data/log/massage_<tanggal_jam>.csv`.

## 8. Tanpa GUI (CLI)

```bash
ros2 run smm_pijat plan_cli templates                                 # daftar template
ros2 run smm_pijat plan_cli sessions                                  # daftar sesi scan
ros2 run smm_pijat plan_cli plan <folder sesi> -t relaksasi_punggung bahu
ros2 topic pub --once /smm/massage/plan_file std_msgs/msg/String "{data: '<plan.json>'}"
ros2 service call /smm/massage/start std_srvs/srv/Trigger
ros2 run smm_pijat gantry_check --port /dev/ttyUSB0                   # diagnosa ESP32 (gantry tidak bergerak)
```

## 9. Test

```bash
cd ~/smm_ws/src/smm_pijat
python3 -m pytest -q test
```

Semua algoritma (kinematika, scan, template, koordinator, protokol serial) diuji tanpa hardware.

---

## 10. Keamanan

- **`dry_run: true` adalah bawaan.** Semua gerakan dinaikkan 50 mm (di udara). Mode kontak harus dinyalakan
  dari GUI dan dikonfirmasi, dan ditolak bila firmware lengan bukan `6.7.2-massage` atau load cell belum
  dikalibrasi.
- Kedalaman maksimal 20 mm, ditekan bertahap 2 mm. Batas gaya 15 N dicek di software **dan** di firmware
  (force stop di dalam loop motor Teensy).
- Gantry hanya berpindah area setelah lengan naik ke ketinggian transit.
- E-stop gantry, topik `/safety/estop`, atau tombol **E-STOP** di GUI menghentikan sesi.
- ⚠️ **Gerakan AR4 yang sedang berjalan tidak bisa dihentikan dari PC.** E-stop fisik adalah pengaman utama.

## 11. Masalah umum

| Gejala | Penyebab dan solusi |
|---|---|
| GUI: "gantry: TIDAK ada /current_position" | ESP32 hanya menyambung ke micro-ROS agent saat boot. Biarkan `mcu_reset:=true`, atau hentikan launch lalu jalankan `ros2 run smm_pijat gantry_check --port <port ESP32>`. |
| Angka posisi gantry kembali (0, 0) | ESP32 baru reboot: lakukan **Homing gantry** lagi. |
| Sumbu Y gantry tidak bergerak | Turunkan kecepatan. Firmware membatasi Y ke `max_speed_y_mm_s` (bawaan 10 mm/s). Kalau angka Y di GUI berubah tetapi kereta diam: cek driver, motor, kabel Y. |
| "lengan sedang sibuk" | Klik **Abort**, lalu **Hubungkan lengan** lagi. |
| "E-stop lengan aktif" | Tombol E-stop tertekan atau kabelnya lepas. Lepaskan, lalu **Hubungkan lengan**. |
| "LiDAR TIDAK terdeteksi" | Cek kabel USB dan adaptor daya LiDAR, lalu jalankan launch lagi. |
| Mode kontak ditolak | Firmware lengan bukan `6.7.2-massage`, atau load cell belum aktif/terkalibrasi. |

## 12. Lisensi

- Software PC (`src/`), firmware gantry (`firmware/gantry_esp32`), dan dokumentasi:
  [MIT License](LICENSE).
- Firmware lengan (`firmware/arm_teensy`) adalah turunan AR4 Robot Control Software karya Chris Annin
  dan **tetap memakai lisensi aslinya** ([`firmware/arm_teensy/LICENSE`](firmware/arm_teensy/LICENSE)):
  boleh dibagikan dan diubah secara gratis dengan mencantumkan hak cipta aslinya, tetapi **tidak boleh dijual**.
