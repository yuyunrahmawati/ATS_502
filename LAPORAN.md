# Laporan Proyek — ATS-502 Autonomous ASV

**Simulasi robot mobile diferensial: navigasi otonom + deteksi kamera**
Platform: ROS 2 Jazzy · Gazebo Sim · RViz2 · Ubuntu 24.04
Repositori: <https://github.com/YannSipemalas/ATS-502-AUTONOMOUS-ASV>

---

## 1. Ringkasan

Robot diferensial mengikuti lintasan di arena 4,5 × 4,5 m menggunakan **Pure Pursuit**. Robot melewati setiap gerbang bola (hijau–merah) dan berhenti di titik finish. Kamera robot mendeteksi **kotak biru dan hijau**, lalu menyimpan foto beserta metadata (pose, waypoint, deteksi) pada waypoint yang ditentukan. Seluruh sistem dijalankan lewat script shell tanpa `colcon`.

**Hasil utama:** navigasi otonom berjalan penuh, dan dua run uji menghasilkan 6 foto sesuai aturan (lihat bagian 7).

---

## 2. Tujuan

1. Mensimulasikan robot diferensial di arena Gazebo yang sesuai denah.
2. Menjalankan navigasi otonom melewati gerbang bola dan kembali ke start.
3. Mendeteksi dan memotret kotak biru dan hijau secara otomatis pada waypoint tertentu.
4. Memvisualisasikan arena, jalur, dan robot di RViz2.

---

## 3. Arsitektur Sistem

```
generate_arena.py ──► worlds/arena.world + config/arena_layout.json
                                 │
   Gazebo Sim (run_sim.sh) ◄─────┘
     ├─ DiffDrive: /cmd_vel ──► /odom + TF odom→base_footprint
     └─ Kamera 15 Hz ──► /camera/image_raw
                              │
 run_rviz.sh: bridge, TF world→odom, robot_state_publisher, marker, RViz2
                              │
 auto_nav.py ──► /cmd_vel, /nav_path_strip, /nav/active_waypoint
                              │
 camera_capture.py ◄──────────┘──► /camera/detections/image_raw + captured_images/
```

| Topik | Fungsi |
|---|---|
| `/cmd_vel` | Perintah kecepatan dari navigasi |
| `/odom`, TF | Odometri dan pose robot |
| `/camera/image_raw` | Citra kamera mentah (15 Hz) |
| `/camera/detections/image_raw` | Citra dengan overlay deteksi |
| `/nav/active_waypoint` | Nama waypoint aktif (pemicu capture) |
| `/nav_path_strip`, `/arena_markers` | Visualisasi jalur dan arena di RViz |

---

## 4. Komponen

### 4.1 Robot ([model.sdf](models/robot/model.sdf), [robot.urdf](urdf/robot.urdf))

| Parameter | Nilai |
|---|---|
| Dimensi | ±0,204 × 0,212 × 0,108 m |
| Massa badan | 1,3 kg |
| Roda | r = 0,035 m, jarak roda 0,1865 m |
| Penopang | Caster bola depan (r = 12 mm, gesekan 0) |
| Sensor | Kamera 640×480, FOV 80°, 15 Hz; IMU 100 Hz |
| Plugin | DiffDrive (odom 30 Hz), JointStatePublisher |
| Batas akselerasi | Linier 1,0 m/s²; sudut 4,0 rad/s² |

SDF dipakai untuk fisika dan collision di Gazebo. URDF dipakai untuk visualisasi dan TF di RViz2.

### 4.2 Arena ([generate_arena.py](generate_arena.py))

- Sumber tunggal layout. Menghasilkan `worlds/arena.world` dan `config/arena_layout.json`.
- Koordinat dikonversi dari piksel denah: `X = (px−153)/735×4,5`, `Y = (915−py)/735×4,5`.
- Lintasan berupa 26 titik (garis hitam lebar 5 cm). Start di kanan-bawah (3,9; 0,857).
- Bola berjari-jari 2 cm. Hijau di luar lintasan, merah di dalam. Gerbang: kanan 3, atas 4, kiri 3.
- Kotak capture biru dan hijau setinggi 0,15 m. Bola hijau sisi start dinonaktifkan.

### 4.3 Navigasi ([auto_nav.py](scripts/auto_nav.py))

| Aspek | Rincian |
|---|---|
| Waypoint | `start_straight`, `pre_right_3`, titik lintasan `track_N`, titik tengah tiap gerbang, `finish` |
| Gerbang | Titik tengah pasangan bola disisipkan pada segmen lintasan terdekat. Robot **wajib** melewati semuanya berurutan |
| Kontrol | Pure Pursuit, lookahead 0,28 m |
| Kecepatan | v_max 0,2 m/s; w_max 1,0 rad/s; kecepatan melambat di tikungan dan dekat gerbang (±0,08 m/s) |
| Akselerasi | Linier 0,35; sudut 1,5; lateral 0,30 |
| Toleransi | 0,06 m untuk gerbang dan finish |
| Rotasi di tempat | Jika error arah > 150° |
| Kontrol loop | 30 Hz, pose dari TF `world→base_footprint` |
| Safety | Prediksi gerakan 0,35 s ke depan terhadap bola statis. Berhenti jika risiko kontak |
| Fail-safe | Berhenti jika TF hilang > 1 s. Twist nol dikirim saat Ctrl+C |

> [!NOTE]
> Safety controller hanya memeriksa bola statis yang ada di layout. Ini bukan detektor rintangan umum.

### 4.4 Kamera ([camera_capture.py](scripts/camera_capture.py))

- **Deteksi kotak** (HSV): hijau H 35–88, biru H 95–135. Syarat: luas ≥ 1200 px, dimensi ≥ 20 px, 4–6 sudut, fill ≥ 0,45, tidak menyentuh >1 tepi gambar.
- **Deteksi bola** (hijau dan merah): circularity ≥ 0,62, rasio 0,65–1,45.
- Pemrosesan pada skala 0,5 dan 15 FPS. Overlay dipublikasikan ke `/camera/detections/image_raw`.
- **Aturan capture:** foto disimpan hanya jika waypoint aktif adalah waypoint foto **dan** kotak berwarna sesuai terdeteksi.

| Warna | Waypoint pemicu (peta) | Maks. foto/run |
|---|---|---|
| Biru | `track_18`, `track_19` (29–30) | 2 |
| Hijau | `track_20`, `track_21` (31–32) | 2 |

- Satu foto per waypoint. Penulisan file atomik (file sementara lalu rename).
- Metadata JSON berisi waktu, topik, stempel kamera, waypoint, pose robot (x, y, yaw), bounding box, dan luas kontur.

### 4.5 Skrip pendukung

| File | Fungsi |
|---|---|
| [run_sim.sh](run_sim.sh) | Menjalankan Gazebo dan membuat ulang arena (dengan lock anti-duplikat) |
| [run_rviz.sh](run_rviz.sh) | Bridge, TF statis, robot state, marker, RViz2 |
| [run_camera.sh](run_camera.sh) | Node kamera dan viewer overlay |
| [run_nav.sh](run_nav.sh) | Navigasi (cek node ganda, `use_sim_time:=true`) |
| [run_all.sh](run_all.sh) | Membuka 4 terminal GNOME berurutan (jeda 5/5/2 s) |
| [arena_markers_pub.py](scripts/arena_markers_pub.py) | Marker arena untuk RViz |
| [robot_description_pub.py](scripts/robot_description_pub.py) | Publisher deskripsi robot |
| [tools/](tools/) | Utilitas mesh dan visualisasi robot |

---

## 5. Cara Menjalankan

**Prasyarat:** Ubuntu 24.04, ROS 2 Jazzy (`ros-jazzy-desktop`, `ros-gz`, `ros-gz-sim`, `ros-gz-bridge`, `cv-bridge`, `rqt-image-view`), `python3-opencv`, `python3-numpy`, `gnome-terminal`.

```bash
git clone https://github.com/YannSipemalas/ATS-502-AUTONOMOUS-ASV.git
cd ATS-502-AUTONOMOUS-ASV
source /opt/ros/jazzy/setup.bash
bash run_all.sh        # semua komponen
```

Manual (4 terminal, berurutan): `run_sim.sh` → `run_rviz.sh` → `run_camera.sh` → `run_nav.sh`.

---

## 6. Struktur Repositori

```
├── generate_arena.py, run_*.sh
├── config/    arena_layout.json, arena_rviz.rviz
├── models/robot/   model.sdf, model.config, meshes/
├── scripts/   auto_nav.py, camera_capture.py, arena_markers_pub.py, robot_description_pub.py
├── urdf/      robot.urdf
├── worlds/    arena.world
├── captured_images/   blue_box/, green_box/
├── tools/, waypoint_map.png
```

`urdf/robot_resolved.urdf` dibuat otomatis oleh `run_rviz.sh` dan tidak di-commit.

---

## 7. Hasil Uji (dari metadata `captured_images/`)

Dua run (27 Okt 2026, 15:56 dan 16:08). Total **6 foto**, 3 foto per run.

| Run | Warna | Waypoint | Pose robot (x, y, yaw) | Luas kontur (px) |
|---|---|---|---|---|
| 1 | Biru | `track_18` | 0,46; 1,69; −82,0° | 26.748 |
| 1 | Hijau | `track_20` | 0,58; 0,94; −56,0° | 15.928 |
| 1 | Hijau | `track_21` | 0,90; 0,72; −20,1° | 31.056 |
| 2 | Biru | `track_18` | 0,46; 1,71; −82,3° | 24.712 |
| 2 | Hijau | `track_20` | 0,59; 0,93; −54,2° | 15.956 |
| 2 | Hijau | `track_21` | 0,90; 0,72; −20,2° | 25.988 |

**Analisis:**
- Capture selalu terjadi pada waypoint yang benar. Semua foto sesuai aturan waypoint + deteksi.
- Pose antar-run sangat konsisten (selisih < 0,02 m dan < 2°), sehingga navigasi dapat diulang dengan baik.
- Tidak ada foto biru di `track_19`. Kemungkinan kotak belum terlihat atau tidak lolos filter pada waypoint tersebut. Hasil: 1 dari maks. 2 foto biru per run.

---

## 8. Keterbatasan

- Safety hanya untuk bola statis yang terdaftar. Tidak ada deteksi rintangan tak dikenal atau bergerak.
- Deteksi berbasis warna HSV. Peka terhadap perubahan pencahayaan dan warna.
- Memerlukan `gnome-terminal` untuk `run_all.sh` dan desktop Linux untuk GUI.
- Bukan paket `colcon`, jadi tidak ada direktori `launch/`.

## 9. Saran Pengembangan

1. Selidiki penyebab tidak ada foto biru di `track_19`, lalu sesuaikan ambang deteksi atau pose.
2. Tambahkan sensor jarak (LiDAR) untuk menghindari rintangan umum.
3. Ganti pemicu waypoint tetap dengan trigger berbasis jarak ke objek.
4. Ubah ke paket ROS 2 dengan `launch/` agar peluncuran lebih terstandar.
5. Tambahkan pengujian otomatis untuk generator arena dan logika waypoint.

---

## 10. Kesimpulan

Proyek ini menunjukkan alur otonom penuh dalam simulasi: **generator arena → navigasi Pure Pursuit → deteksi dan capture kamera → visualisasi RViz**. Hasil dua run konsisten dan portabel, karena path aset relatif terhadap hasil clone. Pengembangan berikutnya difokuskan pada penghindaran rintangan dan ketangguhan deteksi.
