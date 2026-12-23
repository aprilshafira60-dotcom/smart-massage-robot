# Struktur Proyek dan Kegunaan Setiap Program

Cara menjalankan ada di [`README.md`](README.md); cara kerja detail ada di [`CATATAN_TEKNIS.md`](CATATAN_TEKNIS.md).

```
smart-massage-robot/                 (repo ini = workspace colcon)
├── README.md                        cara instalasi, build, dan menjalankan
├── LICENSE                          lisensi MIT (kecuali firmware/arm_teensy)
├── CATATAN_STRUKTUR.md              dokumen ini: kegunaan setiap file
├── CATATAN_TEKNIS.md                cara kerja: arsitektur, kinematika, template, homing, kalibrasi
├── ANALISIS_PROGRAM_TERDAHULU.md    analisis program peneliti sebelumnya
├── firmware/
│   ├── gantry_esp32/                firmware ESP32 gantry XY (micro-ROS, PlatformIO)
│   └── arm_teensy/                  firmware Teensy 4.1 lengan AR4 + load cell (PlatformIO)
└── src/smm_pijat/                   paket ROS 2 (software robot pijat, Python)
    ├── config/                      semua pengaturan + template pijat
    ├── launch/                      menjalankan sistem (simulasi / hardware)
    ├── smm_pijat/
    │   ├── core/                    algoritma tanpa ROS (bisa diuji pytest)
    │   ├── hardware/                komunikasi dengan perangkat (lengan, gantry, USB)
    │   ├── nodes/                   node ROS 2
    │   └── gui/                     tampilan operator (PyQt5)
    └── test/                        test otomatis (pytest)

Dibuat otomatis (tidak masuk repo):
  build/  install/  log/             hasil colcon build
  ~/smm_data/                        hasil scan, rencana, dan log sesi pijat
```

---

## 1. `firmware/` — program mikrokontroler

### 1.1 `firmware/gantry_esp32/` — gantry XY (ESP32 + micro-ROS)

| File | Kegunaan |
|---|---|
| `src/main.cpp` | Firmware "Program Gantry XY Fix" + perbaikan sumbu Y. Menggerakkan motor X1+X2 (berpasangan) dan Y (ulir) dengan FastAccelStepper, membaca limit switch (X1=14, X2=13, Y=27) dan E-stop (32). Berkomunikasi lewat micro-ROS: menerima `/target_position`, `/speed`, `/acceleration`, `/calibrate`; mengirim `/current_position` setiap 100 ms. Parameter (skala, batas, arah, kecepatan, batas kecepatan Y) bisa diubah dengan `ros2 param set /gantry_controller ...` dan disimpan di flash. |
| `platformio.ini` | Konfigurasi build PlatformIO (board `esp32dev`, library FastAccelStepper dan micro_ros_platformio, ROS 2 Jazzy, transport serial). |
| `gantry_params.meta` | Menaikkan batas jumlah publisher/subscriber/service micro-ROS yang dibutuhkan server parameter firmware. |

### 1.2 `firmware/arm_teensy/` — lengan AR4 (Teensy 4.1)

| File | Kegunaan |
|---|---|
| `src/main_67.2_massage.cpp` | Firmware AR4 versi `6.7.2-massage` (dasar AR4 6.7.1 karya Chris Annin). Menjalankan perintah serial dari PC (`HO`, `UP`, `LL`, `RP`, `MJ`, `ML`, `RJ`), menghitung IK/FK di Teensy, membaca load cell HX711 (`FQ`, `FT`, `FK`, `FW`, `FL`), menghentikan gerak bila gaya melewati batas (force stop), dan menolak gerak saat E-stop aktif. |
| `src/limit.cpp` | Program uji limit switch J1–J6: mencetak switch yang ditekan ke Serial Monitor, tanpa menggerakkan lengan. |
| `platformio.ini` | Env `teensy41_massage` (E-stop NC, mesin ini), `teensy41_massage_no` (E-stop NO), `teensy41_limit_test`. |
| `LICENSE` | Lisensi asli AR4 (Chris Annin) yang tetap berlaku untuk firmware lengan, plus daftar perubahannya. |

---

## 2. Paket ROS 2 — `src/smm_pijat/`

### 2.1 File paket

| File | Kegunaan |
|---|---|
| `package.xml` | Identitas paket ROS 2 dan dependensinya (rclpy, sensor_msgs, PyQt5, numpy, dll.). |
| `setup.py` | Instalasi paket. Mendaftarkan perintah `ros2 run smm_pijat ...`: `scanner`, `massage`, `sim_gantry`, `sim_sensors`, `gui`, `plan_cli`, `gantry_check`. Juga menyalin `config/` dan `launch/`. |
| `setup.cfg`, `resource/smm_pijat` | File wajib paket ament_python. |

### 2.2 `config/` — semua pengaturan

| File | Kegunaan |
|---|---|
| `hardware.yaml` | **Satu-satunya tempat pengaturan mesin.** Bagian: `data_dir`, `gantry` (topik, batas X/Y, kecepatan, batas kecepatan Y), `arm` (port Teensy, versi firmware wajib, pemasangan lengan, ruang kerja, pose parkir), `lidar` dan `camera` (posisi sensor di kereta), `scan`, `body` (deteksi tubuh), `safety` (batas gaya, `dry_run`, jarak aman). Nilai bertanda TODO harus diukur di mesin. |
| `ar4_robot_params.yaml` | Parameter lengan AR4 (rasio gear, arah motor, batas sudut, DH, kalibrasi, load cell). Dikirim ke Teensy dengan perintah `UP` setiap lengan terhubung. |
| `camera_c922.yaml` | Kalibrasi intrinsik kamera Logitech C922 (untuk panorama). |
| `templates/*.yaml` | Template gerakan pijat (lihat 2.3). |

### 2.3 `config/templates/` — template pijat

Posisi titik ditulis **relatif terhadap landmark tubuh**, sehingga template yang sama pas untuk pasien
tinggi maupun pendek. Format lengkap: `CATATAN_TEKNIS.md` bagian 5.

| Template | Teknik | Isi |
|---|---|---|
| `akupresur_punggung.yaml` | pressing | Garis dalam BL13–BL18 (45 mm), garis luar BL42/44/47 (90 mm), area ginjal ditekan ringan 4 mm. |
| `bahu.yaml` | kneading, pressing, sweeping | Kneading trapezius dan infraspinatus, pressing GB21 dan SI11, urut melintang bahu. |
| `pinggang.yaml` | pressing, kneading | BL23 ringan, BL25, BL26, kneading quadratus lumborum. |
| `bokong_paha.yaml` | pressing, kneading | Pressing BL54, GB30, BL36, BL37; kneading gluteus medius dan hamstring; lipat lutut dihindari. |
| `relaksasi_punggung.yaml` | sweeping | Urut panjang kiri-kanan tulang belakang dari bahu ke pinggul (lengan + gantry bersamaan). |
| `kaki_belakang.yaml` | sweeping | Urut paha belakang dan betis, lipat lutut dilewati. |

### 2.4 `launch/` — menjalankan sistem

| File | Kegunaan |
|---|---|
| `sim.launch.py` | Seluruh sistem **tanpa hardware**: gantry, LiDAR, kamera, dan lengan tiruan + scanner + massage + GUI (+ RViz opsional). |
| `hardware.launch.py` | Mesin sungguhan: mencari port ESP32 dan LiDAR otomatis, me-reboot ESP32, menjalankan micro-ROS agent dan driver LiDAR (dijalankan ulang bila mati), kamera C922 bila ada, scanner, massage, GUI. Mencetak port yang dipakai. |

### 2.5 `smm_pijat/core/` — algoritma (tanpa ROS)

| File | Kegunaan |
|---|---|
| `config.py` | Membaca `hardware.yaml` menjadi objek `Config`, memeriksa nilai yang salah, mencari folder config dan template. |
| `frames.py` | Sistem koordinat: `GantryLimits` (batas gantry), `Workspace` (ruang kerja lengan), `ArmMount` (konversi koordinat lengan ↔ dunia mengikuti posisi gantry), `RigidMount` (posisi LiDAR/kamera di kereta). |
| `geometry.py` | Bantuan jalur (polyline): sampling ulang, titik pada fraksi jalur, panjang jalur. |
| `kinematics.py` | **Kinematika AR4**, replika Python dari firmware: DH termodifikasi, FK (sudut → posisi), IK numerik (posisi → sudut) dengan wrist F/N, cek batas sudut. |
| `sim_body.py` | Manusia tengkurap sintetis di atas kasur, untuk test dan simulator sensor. |

**`core/scan/` — dari scan menjadi model tubuh**

| File | Kegunaan |
|---|---|
| `assembler.py` | Menggabungkan data LiDAR dengan posisi gantry saat itu menjadi titik 3D; `PositionHistory` menginterpolasi posisi gantry per waktu. |
| `body_model.py` | Membuat model tubuh: bidang kasur (RANSAC), height map, pemisahan tubuh dari kasur, arah kepala, **landmark** (leher, bahu, pinggang, pinggul, lutut, pergelangan kaki) dan garis tulang belakang. |
| `panorama.py` | Menyusun foto panorama tubuh dari frame kamera selama gantry bergerak, dan gambar height map berbayang. |
| `pcd.py` | Baca/tulis point cloud `.pcd` (bisa dibuka di RViz/CloudCompare). |
| `session.py` | Menyimpan dan memuat **sesi scan** di `~/smm_data/sesi/<tanggal_jam>/`, daftar sesi, impor scan lama. |

**`core/templates/` — dari template menjadi rencana pijat**

| File | Kegunaan |
|---|---|
| `library.py` | Membaca file template YAML dan memeriksa formatnya. |
| `body_coords.py` | `BodyFrame`: mengubah koordinat tubuh (segment/s/lateral) menjadi titik dunia di permukaan tubuh hasil scan, termasuk pencerminan kiri-kanan. |
| `generator.py` | Menempatkan template terpilih di tubuh → `MassagePlan`. Titik di luar tubuh dibuang; tinggi tubuh tertinggi disimpan untuk tinggi transit. |
| `cli.py` | Membuat rencana tanpa GUI: `ros2 run smm_pijat plan_cli`. |

**`core/motion/` — eksekusi pijat**

| File | Kegunaan |
|---|---|
| `techniques.py` | Daftar teknik (pressing, kneading, sweeping, kneading_path) dan validasi parameternya. |
| `tasks.py` | `MassageTask` dan `MassagePlan`: rencana berisi geometri nyata (mm). Simpan/muat `plan_*.json`. |
| `coordinator.py` | **Inti eksekusi.** Mengatur gantry dan lengan: cek jangkauan, pose siap, tare load cell di udara, tinggi transit aman, gantry dulu lalu lengan (atau bersamaan), pressing/kneading/sweeping, force stop (>15 N), batal oleh operator, titik tak terjangkau dilewati, log CSV. |

### 2.6 `smm_pijat/hardware/` — komunikasi dengan perangkat

| File | Kegunaan |
|---|---|
| `ar4_protocol.py` | Menyusun dan membaca perintah serial firmware AR4, posisi, flag alarm, dan force stop. |
| `ar4_client.py` | `Ar4SerialClient` (bicara ke Teensy lewat USB, bisa dibatalkan saat Abort/E-stop) dan `Ar4Simulator` (lengan tiruan dengan kinematika dan load cell sintetis). Antarmukanya sama. |
| `firmware.py` | Mengecek versi firmware dari balasan `HO`. Mode kontak hanya diizinkan dengan `6.7.2-massage` + load cell aktif dan terkalibrasi. |
| `gantry.py` | Antarmuka gantry XY untuk koordinator dan scanner: `GantryStatus` (status dari `/current_position.z`), `HomingTracker` (menyimpulkan status homing untuk firmware yang hanya melaporkan E-stop), `SimGantry` (gantry tiruan, Y lebih lambat seperti firmware), dan bantuan kalibrasi skala mm. |
| `robot_params.py` | Membaca `ar4_robot_params.yaml`, status kalibrasi, arah pencarian limit switch, konfigurasi load cell. |
| `gantry_check.py` | `ros2 run smm_pijat gantry_check`: diagnosa ESP32 gantry (reboot lewat USB, baca pesan boot, coba micro-ROS agent, tunggu `/current_position`) tanpa menggerakkan gantry. |
| `devices.py` | Mencari perangkat USB saat launch hardware: membedakan LiDAR dan ESP32, mencari kamera C922 lewat nama USB (webcam laptop ditolak). |

### 2.7 `smm_pijat/nodes/` — node ROS 2

| File | Perintah | Kegunaan |
|---|---|---|
| `scanner_node.py` | `ros2 run smm_pijat scanner` | Menggerakkan gantry menyapu tubuh, mengumpulkan LiDAR + kamera, membuat model tubuh, menyimpan sesi. Layanan `/smm/scan/*` dan `/smm/gantry/home`. |
| `massage_node.py` | `ros2 run smm_pijat massage` | Memuat rencana, menghubungkan lengan (asli atau simulasi), kalibrasi, tare, parkir, menjalankan koordinator. Layanan `/smm/massage/*` dan `/smm/arm/*`, status untuk GUI. |
| `sim_gantry_node.py` | `ros2 run smm_pijat sim_gantry` | Gantry tiruan dengan topik yang sama seperti ESP32. Meniru firmware: urutan homing, Y lebih lambat, `z` = E-stop (`status_bits:=true` untuk firmware dengan bit status). |
| `sim_sensors_node.py` | `ros2 run smm_pijat sim_sensors` | LiDAR dan kamera tiruan yang "melihat" tubuh sintetis. |
| `ros_common.py` | — | Bantuan bersama: parameter dari config, `RosGantry` (gantry lewat topik ROS), konversi gambar dan point cloud, rotasi, `EventLog`. |

### 2.8 `smm_pijat/gui/` — tampilan operator (PyQt5)

| File | Kegunaan |
|---|---|
| `main_window.py` | Jendela utama (`ros2 run smm_pijat gui`). Tab **Persiapan** (hubungkan/kalibrasi lengan, tare, parkir, gerak dan homing gantry, LiDAR live, kamera bila ada) → **Scan** → **Tubuh & Template** (landmark, pilih template, buat rencana) → **Eksekusi** (dry-run/kontak, mulai, jeda, abort, tampilan lengan) → **Kalibrasi gantry** (parameter ESP32, samakan batas, skala mm), plus tombol E-STOP. |
| `ros_bridge.py` | Jembatan Qt ↔ ROS: memanggil layanan, membaca/menulis parameter node lain, menerima status dan data sensor tanpa membuat GUI macet, menjalankan `HomingTracker`. |
| `body_view.py` | Gambar tubuh dari atas: height map/panorama, landmark (bisa digeser), titik rencana pijat. |
| `arm_view.py` | Gambar lengan AR4 dari sudut joint yang dilaporkan (FK): tampak atas dan penampang melintang. |

### 2.9 `test/` — test otomatis (`python3 -m pytest -q test`)

| File | Yang diuji |
|---|---|
| `test_kinematics.py` | FK/IK sama dengan rumus firmware, program pijat lama terjangkau, simulator lengan, kalibrasi simulasi, transit tidak menembus tubuh. |
| `test_coordinator.py` | Dry-run tetap di udara, kedalaman pressing, force stop lalu lengan naik, batal oleh operator, titik tak terjangkau dilewati, kneading, sweeping panjang. |
| `test_templates.py` | Semua template valid, titik berada di tubuh, mirror kiri-kanan, simpan/muat rencana, jarak aman dari tulang belakang dan lipat lutut. |
| `test_scan.py` | Penggabungan LiDAR, bidang kasur, landmark, deteksi kepala, panorama, sesi. |
| `test_protocol.py` | Format perintah serial AR4 sama dengan cara firmware membacanya. |
| `test_robot_params.py` | `ar4_robot_params.yaml` cocok dengan konfigurasi HMI (dilewati bila file HMI tidak ada). |
| `test_firmware_guard.py` | Mode kontak ditolak jika firmware/load cell tidak sesuai; env firmware ada di `platformio.ini`. |
| `test_gantry_homing.py` | Status homing (bit status dan `HomingTracker`), scan/pijat ditolak sebelum homing, perbaikan sumbu Y di firmware, Y simulator lebih lambat. |
| `test_estop_devices.py` | E-stop lengan dikenali saat menghubungkan, firmware memblokir gerak saat E-stop, webcam laptop tidak dipakai, scan butuh data LiDAR. |
| `test_gui_binding.py` | pyqtgraph memakai PyQt5 (bukan PyQt6). |
| `test_event_log.py` | Log info/warn/error berjalan di rclpy. |

---

## 3. Data hasil pemakaian — `~/smm_data/`

```
~/smm_data/sesi/<YYYYmmdd_HHMMSS>/
    session.json      parameter scan, jumlah titik, catatan
    cloud.pcd         point cloud LiDAR (bisa dibuka di RViz/CloudCompare)
    body.json         landmark tubuh, arah kepala, bidang kasur
    body_model.npz    height map, mask tubuh, garis tulang belakang
    panorama.png      foto panorama kamera (+ panorama.json: pemetaan piksel ↔ dunia)
    heightmap.png     gambar height map berbayang
    plans/plan_*.json rencana pijat yang dibuat dari scan ini
~/smm_data/log/massage_<YYYYmmdd_HHMMSS>.csv
    rekaman tiap sesi pijat: waktu, langkah, teknik, fase, target, kontak, posisi tool,
    posisi gantry, posisi yang dilaporkan lengan, gaya (N), dry_run
```

Folder ini berisi data pasien dan **tidak** masuk repo.

---

## 4. Alur kerja (file mana yang bekerja)

1. **Scan** — `scanner_node.py` → `assembler.py` → `body_model.py` + `panorama.py` → `session.py` menyimpan ke `~/smm_data/sesi/`.
2. **Rencana** — GUI / `cli.py` → `library.py` membaca template → `body_coords.py` + `generator.py` → `plan_*.json`.
3. **Eksekusi** — `massage_node.py` → `coordinator.py` → `kinematics.py` (cek jangkauan) → `ar4_client.py` (lengan, Teensy) + `ros_common.RosGantry` (gantry, ESP32) → log CSV.
4. **Keamanan** — `firmware.py` (izin kontak), force stop 15 N di firmware dan `coordinator.py`, E-STOP di GUI, `dry_run` aktif secara bawaan.
