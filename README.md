# ATS-502 Autonomous ASV — Simulasi Robot Mobile Otonom dengan ROS 2

> Simulasi robot beroda dua yang **berjalan sendiri** mengelilingi arena, **melewati gerbang bola** secara berurutan, lalu **memotret kotak berwarna** secara otomatis menggunakan kamera.

| | |
|---|---|
| **Platform** | ROS 2 Jazzy · Gazebo Sim · RViz2 · Ubuntu 24.04 LTS |
| **Bahasa** | Python 3 (`rclpy`, OpenCV, NumPy) |
| **Penyusun** | Yuyun Rahmawati |

---

## Daftar Isi

1. [Gambaran Singkat](#1-gambaran-singkat)
2. [Istilah Penting (untuk Pemula)](#2-istilah-penting-untuk-pemula)
3. [Cara Kerja Sistem](#3-cara-kerja-sistem)
4. [Peta Arena dan Rute Robot](#4-peta-arena-dan-rute-robot)
5. [Penjelasan Setiap Komponen](#5-penjelasan-setiap-komponen)
6. [Persyaratan](#6-persyaratan)
7. [Instalasi](#7-instalasi)
8. [Menjalankan Simulasi](#8-menjalankan-simulasi)
9. [Memeriksa Hasil](#9-memeriksa-hasil)
10. [Hasil Pengujian dan Bukti Foto](#10-hasil-pengujian-dan-bukti-foto)
11. [Struktur Folder](#11-struktur-folder)
12. [Pemecahan Masalah](#12-pemecahan-masalah)
13. [Keterbatasan dan Pengembangan Berikutnya](#13-keterbatasan-dan-pengembangan-berikutnya)

---

## 1. Gambaran Singkat

Proyek ini adalah **simulasi** (tidak memakai robot fisik). Seluruh kegiatan terjadi di komputer:

1. **Arena dibuat otomatis.** Ukurannya 4,5 × 4,5 m. Di dalamnya ada garis lintasan hitam, pasangan bola hijau–merah yang membentuk **10 gerbang**, serta **dua kotak** (biru dan hijau) yang harus difoto.
2. **Robot berjalan sendiri.** Robot mengikuti 38 titik tujuan (*waypoint*) dengan algoritma **Pure Pursuit**. Robot harus melewati bagian tengah setiap gerbang secara berurutan, lalu berhenti di garis finish.
3. **Kamera memotret otomatis.** Saat robot berada di titik foto yang sudah ditentukan **dan** kamera benar-benar melihat kotak dengan warna yang tepat, gambar disimpan bersama data posisi robot.
4. **Semua bisa dipantau.** Gazebo menampilkan dunia 3D, RViz2 menampilkan peta, jalur, dan posisi robot, sedangkan `rqt_image_view` menampilkan hasil deteksi kamera.

**Ringkasan hasil uji:**

| Indikator | Hasil |
|---|---|
| Navigasi otonom | Berhasil penuh: 38 waypoint, 10 gerbang wajib, sampai finish |
| Foto otomatis | 6 foto dari 2 kali uji (3 foto per uji) |
| Konsistensi antar-uji | Selisih posisi < 0,02 m dan selisih arah < 2° |

---

## 2. Istilah Penting (untuk Pemula)

| Istilah | Arti sederhana |
|---|---|
| **ROS 2** | *Robot Operating System*. Kerangka kerja agar program-program robot bisa saling bertukar data. |
| **Node** | Satu program ROS yang punya satu tugas, misalnya node navigasi atau node kamera. |
| **Topik (*topic*)** | "Saluran" pengiriman data antar-node. Contoh: `/cmd_vel` berisi perintah kecepatan. |
| **Gazebo Sim** | Simulator fisika 3D. Di sini robot, arena, dan kamera "hidup". |
| **RViz2** | Alat visualisasi untuk melihat apa yang "dipikirkan" robot: posisi, jalur, dan marker. |
| **TF** | Sistem ROS yang mencatat posisi satu bingkai koordinat terhadap bingkai lain, misalnya posisi robot terhadap arena. |
| **Odometri (`/odom`)** | Perkiraan posisi robot berdasarkan putaran roda. |
| **Robot diferensial** | Robot dengan dua roda penggerak kiri–kanan. Robot berbelok dengan membedakan kecepatan kedua roda. |
| **Waypoint** | Titik tujuan yang harus didatangi robot satu per satu. |
| **Pure Pursuit** | Algoritma "mengejar titik di depan". Robot selalu mengarah ke titik pada jalur yang berjarak tetap (*lookahead*) di depannya, sehingga gerakannya halus. |
| **HSV** | Cara merepresentasikan warna (*Hue, Saturation, Value*). Lebih mudah dipakai untuk mendeteksi warna daripada RGB. |
| **SDF / URDF** | Format file untuk mendeskripsikan bentuk robot. SDF dipakai Gazebo, sedangkan URDF dipakai RViz2. |

---

## 3. Cara Kerja Sistem

Seluruh program berkomunikasi melalui topik ROS 2. File `generate_arena.py` menjadi **satu-satunya sumber koordinat arena**, sehingga Gazebo, RViz2, dan navigasi selalu memakai denah yang sama.

```mermaid
flowchart TD
    A["generate_arena.py"] -->|"membuat"| B["worlds/arena.world"]
    A -->|"membuat"| C["config/arena_layout.json"]
    B --> D["Gazebo Sim (run_sim.sh)"]
    C --> E["auto_nav.py (navigasi)"]
    C --> F["arena_markers_pub.py (marker RViz2)"]
    E -->|"/cmd_vel"| D
    D -->|"/odom + TF"| E
    D -->|"/camera/image_raw"| G["camera_capture.py (deteksi kamera)"]
    E -->|"/nav/active_waypoint"| G
    G -->|"foto PNG + JSON"| H["captured_images/"]
    G -->|"/camera/detections/image_raw"| I["rqt_image_view"]
    E -->|"/nav_path_strip"| J["RViz2"]
    F -->|"/arena_markers"| J
```

**Alurnya dalam bahasa sehari-hari:**

1. `generate_arena.py` menggambar arena dan menyimpan koordinat semua objek.
2. Gazebo memuat arena dan robot. Plugin *DiffDrive* menggerakkan roda sesuai perintah di `/cmd_vel`, lalu melaporkan posisi robot melalui `/odom` dan TF.
3. `auto_nav.py` membaca posisi robot, menghitung arah ke waypoint berikutnya, lalu mengirim perintah kecepatan ke `/cmd_vel`. Nama waypoint yang sedang dituju diumumkan di `/nav/active_waypoint`.
4. `camera_capture.py` memeriksa setiap gambar kamera. Jika waypoint aktif adalah titik foto dan kotak berwarna yang sesuai terlihat, foto disimpan.
5. RViz2 dan `rqt_image_view` menampilkan semuanya agar mudah dipantau.

### Topik utama

| Topik | Pengirim → Penerima | Isi |
|---|---|---|
| `/cmd_vel` | navigasi → Gazebo | Perintah kecepatan maju dan putar |
| `/odom`, TF | Gazebo → navigasi, RViz2 | Posisi dan arah robot |
| `/camera/image_raw` | Gazebo → node kamera | Gambar kamera mentah (15 Hz) |
| `/camera/detections/image_raw` | node kamera → viewer | Gambar dengan kotak penanda hasil deteksi |
| `/nav/active_waypoint` | navigasi → node kamera | Nama waypoint aktif, menjadi pemicu foto |
| `/nav_path_strip`, `/arena_markers` | navigasi/marker → RViz2 | Gambar jalur dan objek arena |

---

## 4. Peta Arena dan Rute Robot

![Peta waypoint arena, lintasan, bola, dan zona capture kotak](waypoint_map.png)

*Gambar 1. Peta waypoint. Garis hitam adalah lintasan, garis biru putus-putus adalah rute antar-waypoint, angka menunjukkan urutan waypoint, dan lingkaran biru/hijau adalah zona foto kotak (radius 0,40 m).*

**Cara membaca peta:**

- **Bintang oranye** di kanan bawah adalah posisi awal robot, sekitar (3,90; 0,30) m, menghadap ke atas (+Y).
- **Garis merah** di atasnya adalah garis start/finish.
- Robot bergerak **berlawanan arah jarum jam**: naik di sisi kanan → bergerak ke kiri di sisi atas → turun di sisi kiri → kembali ke kanan di sisi bawah.
- **Bola hijau** berada di sisi luar lintasan dan **bola merah** di sisi dalam. Setiap pasangan membentuk gerbang: 3 di kanan, 4 di atas, dan 3 di kiri.
- **Kotak biru** dan **kotak hijau** berada di kiri bawah. Robot memotretnya saat melewati waypoint 29–32.

---

## 5. Penjelasan Setiap Komponen

### 5.1 Model robot

| File | Fungsi |
|---|---|
| [`models/robot/model.sdf`](models/robot/model.sdf) | Model **fisika** untuk Gazebo: badan, roda, caster, kamera, IMU, dan plugin penggerak |
| [`urdf/robot.urdf`](urdf/robot.urdf) | Model **visual** untuk RViz2 dan TF |
| [`models/robot/meshes/`](models/robot/meshes/) | Bentuk 3D badan robot (`.stl`) |

| Parameter | Nilai |
|---|---|
| Dimensi (P × L × T) | ± 0,204 × 0,212 × 0,108 m |
| Massa badan | 1,3 kg |
| Roda | Radius 0,035 m, jarak antar-roda 0,1865 m |
| Penopang | Caster bola di depan (radius 12 mm, tanpa gesekan) |
| Kamera | 640 × 480 piksel, FOV 80°, 15 Hz, dipasang di depan |
| IMU | 100 Hz |
| Plugin | DiffDrive (odometri 30 Hz) dan JointStatePublisher |

> [!NOTE]
> Path mesh ditulis relatif (`model://robot/meshes/robot_body.stl`). `run_sim.sh` menambahkan folder `models/` ke `GZ_SIM_RESOURCE_PATH`, sedangkan `run_rviz.sh` membuat `urdf/robot_resolved.urdf` secara otomatis. Anda **tidak perlu mengubah path apa pun** setelah melakukan clone.

### 5.2 Arena — [`generate_arena.py`](generate_arena.py)

- Membuat `worlds/arena.world` (untuk Gazebo) dan `config/arena_layout.json` (untuk navigasi dan RViz2).
- Koordinat diambil dari gambar denah lalu dikonversi ke meter:
  `X = (px − 153) / 735 × 4,5` dan `Y = (915 − py) / 735 × 4,5`.
- Lintasan terdiri atas 26 titik, berupa garis hitam selebar 5 cm.
- Bola memiliki radius 2 cm. Bola hijau di samping garis start sengaja **dinonaktifkan** agar tidak menghalangi robot.
- Kotak foto (biru dan hijau) memiliki tinggi 0,15 m.

Arena dapat dibuat ulang kapan saja dengan:

```bash
python3 generate_arena.py
```

### 5.3 Navigasi — [`scripts/auto_nav.py`](scripts/auto_nav.py)

Daftar 38 waypoint dibentuk otomatis:

| Kelompok | Jumlah | Keterangan |
|---|---|---|
| Titik awal | 2 | `start_straight`, `pre_right_3` |
| Titik lintasan | 25 | `track_1` sampai `track_25` |
| Titik tengah gerbang | 10 | Disisipkan pada segmen lintasan terdekat agar robot lewat tepat di tengah celah bola |
| Finish | 1 | `finish` |

| Aspek | Nilai | Penjelasan |
|---|---|---|
| Algoritma | Pure Pursuit, *lookahead* 0,28 m | Robot mengarah ke titik 28 cm di depannya pada jalur |
| Frekuensi kontrol | 30 Hz | Perintah diperbarui 30 kali per detik |
| Kecepatan maksimum | 0,2 m/s maju; 1,0 rad/s putar | Melambat hingga ± 0,08 m/s di tikungan dan gerbang |
| Akselerasi | Linier 0,35 m/s²; sudut 1,5 rad/s²; lateral 0,30 m/s² | Mencegah gerakan menyentak |
| Toleransi | 0,06 m | Robot dianggap sampai jika berada dalam radius 6 cm dari gerbang atau finish |
| Putar di tempat | Jika selisih arah > 150° | Robot berputar dulu sebelum maju |
| Sumber posisi | TF `world → base_footprint` | |
| Pengaman (*safety*) | Memprediksi gerakan 0,35 detik ke depan | Robot berhenti jika diprediksi akan menyentuh bola |
| *Fail-safe* | Berhenti jika TF hilang > 1 detik | Saat `Ctrl+C`, perintah kecepatan nol dikirim |

> [!IMPORTANT]
> Pengaman hanya mengenali **bola statis yang tercatat di layout arena**. Sistem ini tidak dapat menghindari benda lain yang tidak dikenal atau bergerak.

### 5.4 Kamera dan pengambilan foto — [`scripts/camera_capture.py`](scripts/camera_capture.py)

**Langkah deteksi kotak:**

1. Gambar kamera diperkecil menjadi setengah ukuran agar proses lebih cepat.
2. Gambar diubah ke ruang warna HSV.
3. Piksel disaring berdasarkan warna: **hijau** H 35–88 dan **biru** H 95–135.
4. Setiap area berwarna diperiksa. Area tersebut dianggap kotak jika:
   - luasnya ≥ 1200 piksel dan setiap sisinya ≥ 20 piksel,
   - memiliki 4–6 sudut,
   - tingkat isi (*fill*) ≥ 0,45,
   - tidak menyentuh lebih dari satu tepi gambar.
5. Bola hijau dan merah juga dideteksi (circularity ≥ 0,62), tetapi **hanya untuk tampilan**, bukan untuk foto.

**Aturan pengambilan foto** — foto disimpan hanya jika **kedua** syarat terpenuhi:

```text
waypoint aktif termasuk titik foto   DAN   kotak dengan warna yang sesuai terdeteksi
```

| Warna kotak | Waypoint pemicu | Nomor di peta | Maks. foto per putaran |
|---|---|---|---|
| Biru | `track_18`, `track_19` | 29–30 | 2 |
| Hijau | `track_20`, `track_21` | 31–32 | 2 |

- Setiap waypoint hanya menghasilkan **satu foto**.
- File ditulis secara **atomik** (ditulis ke file sementara, lalu diganti nama) sehingga tidak ada file yang rusak atau setengah jadi.
- Setiap foto `.png` disertai file `.json` berisi metadata.

**Format nama file:**

```text
20261027_155642_851640+0700_blue_box_01.png
└─tanggal┘└─waktu──────┘└zona┘└warna─┘└no┘
```

**Contoh isi metadata JSON:**

```json
{
  "object": "box_capture_blue",
  "color": "blue",
  "captured_at_local": "2026-10-27T15:56:42.851640+07:00",
  "camera_topic": "/camera/image_raw",
  "capture_waypoint": "track_18",
  "robot_pose": { "x": 0.460, "y": 1.695, "yaw_deg": -81.97 },
  "detection": {
    "bounding_box_xywh": [30, 80, 226, 138],
    "contour_area_px": 26748.0
  }
}
```

### 5.5 Skrip peluncur (*launcher*)

Proyek ini **tidak** memakai paket `colcon` atau folder `launch/`. Semua dijalankan dengan skrip shell di folder utama:

| File | Fungsi |
|---|---|
| [`run_sim.sh`](run_sim.sh) | Membuat ulang arena lalu menjalankan Gazebo (dilengkapi pengunci agar tidak berjalan ganda) |
| [`run_rviz.sh`](run_rviz.sh) | Menjalankan bridge Gazebo–ROS, TF statis `world → odom`, `robot_state_publisher`, marker arena, dan RViz2 |
| [`run_camera.sh`](run_camera.sh) | Menjalankan node deteksi kamera dan viewer overlay |
| [`run_nav.sh`](run_nav.sh) | Menjalankan navigasi (`use_sim_time:=true`, memeriksa node ganda) |
| [`run_all.sh`](run_all.sh) | Membuka keempat skrip di atas dalam 4 jendela terminal secara berurutan |
| [`scripts/arena_markers_pub.py`](scripts/arena_markers_pub.py) | Mengirim marker arena ke RViz2 |
| [`scripts/robot_description_pub.py`](scripts/robot_description_pub.py) | Mengirim deskripsi robot |
| [`tools/`](tools/) | Utilitas pembuatan mesh dan visualisasi robot |

---

## 6. Persyaratan

| Kebutuhan | Keterangan |
|---|---|
| Sistem operasi | **Ubuntu 24.04 LTS** dengan desktop (bukan server tanpa tampilan) |
| ROS | **ROS 2 Jazzy** |
| Simulator | Gazebo Sim yang kompatibel dengan `ros-gz` versi Jazzy |
| Terminal | `gnome-terminal` (dibutuhkan oleh `run_all.sh`) |
| Internet | Diperlukan saat instalasi paket |

---

## 7. Instalasi

### Langkah 1 — Pasang ROS 2 Jazzy

Ikuti panduan resmi: <https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html>

### Langkah 2 — Pasang paket yang dibutuhkan

```bash
sudo apt update
sudo apt install -y \
  ros-jazzy-desktop \
  ros-jazzy-ros-gz \
  ros-jazzy-ros-gz-sim \
  ros-jazzy-ros-gz-bridge \
  ros-jazzy-cv-bridge \
  ros-jazzy-rqt-image-view \
  python3-opencv \
  python3-numpy \
  gnome-terminal
```

### Langkah 3 — Unduh proyek

```bash
git clone https://github.com/yuyunrahmawati/ATS_502.git
cd ATS_502
```

> [!TIP]
> Tidak ada langkah `colcon build`. Setelah clone, proyek bisa langsung dijalankan.

---

## 8. Menjalankan Simulasi

### Cara cepat (satu perintah)

```bash
source /opt/ros/jazzy/setup.bash
bash run_all.sh
```

Perintah ini membuka 4 jendela terminal secara berurutan, dengan jeda agar setiap komponen siap terlebih dahulu:

| Urutan | Jendela | Jeda sebelum jendela berikutnya |
|---|---|---|
| 1 | Gazebo | 5 detik |
| 2 | RViz | 5 detik |
| 3 | Kamera | 2 detik |
| 4 | Navigasi | — |

> [!NOTE]
> Gazebo dijalankan dengan opsi `-r`, sehingga simulasi langsung berjalan. Robot mulai bergerak setelah jendela **Navigasi** aktif.

### Cara manual (4 terminal)

Cara ini berguna untuk melihat log setiap komponen secara terpisah. Buka 4 terminal di folder proyek, lalu jalankan **berurutan**:

```bash
# Terminal 1 — Gazebo dan arena
source /opt/ros/jazzy/setup.bash
bash run_sim.sh
```

```bash
# Terminal 2 — Bridge, TF, robot state, marker arena, RViz2
source /opt/ros/jazzy/setup.bash
bash run_rviz.sh
```

```bash
# Terminal 3 — Deteksi kamera dan viewer overlay
source /opt/ros/jazzy/setup.bash
bash run_camera.sh
```

```bash
# Terminal 4 — Navigasi waypoint
source /opt/ros/jazzy/setup.bash
bash run_nav.sh
```

Untuk berhenti, tekan **`Ctrl+C`** di setiap terminal.

---

## 9. Memeriksa Hasil

Buka terminal baru, lalu jalankan:

```bash
source /opt/ros/jazzy/setup.bash

ros2 topic list                       # melihat semua topik yang aktif
ros2 topic hz /camera/image_raw       # memastikan kamera berjalan sekitar 15 Hz
ros2 topic echo /nav/active_waypoint  # melihat waypoint yang sedang dituju
find captured_images -type f          # melihat daftar foto yang tersimpan
```

| Yang ingin dilihat | Lokasi |
|---|---|
| Gambar kamera dengan penanda deteksi | Topik `/camera/detections/image_raw` (buka dengan `rqt_image_view`) |
| Foto kotak biru | Folder `captured_images/blue_box/` |
| Foto kotak hijau | Folder `captured_images/green_box/` |

---

## 10. Hasil Pengujian dan Bukti Foto

Pengujian dilakukan **dua kali** pada 27 Oktober 2026 (pukul 15:56 dan 16:08). Data berikut diambil langsung dari file JSON di `captured_images/`.

| Uji | Warna | Waypoint | x (m) | y (m) | Arah (°) | Luas kontur (px) |
|---|---|---|---|---|---|---|
| 1 | Biru | `track_18` | 0,46 | 1,69 | −82,0 | 26.748 |
| 1 | Hijau | `track_20` | 0,58 | 0,94 | −56,0 | 15.928 |
| 1 | Hijau | `track_21` | 0,90 | 0,72 | −20,1 | 31.056 |
| 2 | Biru | `track_18` | 0,46 | 1,71 | −82,3 | 24.712 |
| 2 | Hijau | `track_20` | 0,59 | 0,93 | −54,2 | 15.956 |
| 2 | Hijau | `track_21` | 0,90 | 0,72 | −20,2 | 25.988 |

### Foto hasil uji 1 (pukul 15:56)

| Biru — `track_18` | Hijau — `track_20` | Hijau — `track_21` |
|---|---|---|
| ![Uji 1 kotak biru track_18](captured_images/blue_box/20261027_155642_851640%2B0700_blue_box_01.png) | ![Uji 1 kotak hijau track_20](captured_images/green_box/20261027_155646_728843%2B0700_green_box_01.png) | ![Uji 1 kotak hijau track_21](captured_images/green_box/20261027_155648_784732%2B0700_green_box_02.png) |

### Foto hasil uji 2 (pukul 16:08)

| Biru — `track_18` | Hijau — `track_20` | Hijau — `track_21` |
|---|---|---|
| ![Uji 2 kotak biru track_18](captured_images/blue_box/20261027_160806_666783%2B0700_blue_box_01.png) | ![Uji 2 kotak hijau track_20](captured_images/green_box/20261027_160810_682836%2B0700_green_box_01.png) | ![Uji 2 kotak hijau track_21](captured_images/green_box/20261027_160812_656362%2B0700_green_box_02.png) |

*Bingkai berwarna pada foto adalah bounding box hasil deteksi kotak.*

### Analisis

- ✅ **Foto selalu diambil di waypoint yang benar.** Semua foto memenuhi aturan "waypoint foto + deteksi warna".
- ✅ **Navigasi sangat konsisten.** Posisi robot pada kedua uji hanya berbeda < 0,02 m dan < 2°, sehingga rute dapat diulang dengan baik.
- ✅ **Foto hijau lengkap** (2 dari 2) pada kedua uji.
- ⚠️ **Foto biru hanya 1 dari maksimal 2.** Tidak ada foto di `track_19`. Dugaan sementara: kotak biru sudah keluar dari pandangan kamera atau tidak lolos filter bentuk pada titik tersebut. Dugaan ini **belum diverifikasi**.

---

## 11. Struktur Folder

```text
ATS_502/
├── README.md                     # Dokumen ini
├── generate_arena.py             # Generator arena (sumber tunggal koordinat)
├── run_all.sh                    # Menjalankan semua komponen sekaligus
├── run_sim.sh                    # Gazebo Sim
├── run_rviz.sh                   # Bridge, TF, robot state, marker, RViz2
├── run_camera.sh                 # Deteksi kamera dan viewer
├── run_nav.sh                    # Navigasi waypoint
├── waypoint_map.png              # Peta waypoint dan zona foto
├── config/
│   ├── arena_layout.json         # Koordinat arena (dihasilkan generator)
│   └── arena_rviz.rviz           # Konfigurasi tampilan RViz2
├── models/robot/
│   ├── model.config
│   ├── model.sdf                 # Model fisika, roda, kamera, IMU, plugin
│   └── meshes/                   # robot_body.stl, robot_body_cad.stl
├── urdf/
│   └── robot.urdf                # Model visual untuk RViz2
├── worlds/
│   └── arena.world               # Dunia Gazebo (dihasilkan generator)
├── scripts/
│   ├── auto_nav.py               # Navigasi Pure Pursuit, safety, status
│   ├── camera_capture.py         # Deteksi kotak dan penyimpanan foto
│   ├── arena_markers_pub.py      # Marker arena untuk RViz2
│   └── robot_description_pub.py  # Publisher deskripsi robot
├── captured_images/
│   ├── blue_box/                 # Foto + JSON kotak biru
│   └── green_box/                # Foto + JSON kotak hijau
└── tools/
    ├── make_robot_mesh.py        # Pembuat mesh robot
    ├── stl_prepare.py            # Penyiapan file STL
    └── robot_views.png           # Tampilan proyeksi mesh robot
```

> [!NOTE]
> `urdf/robot_resolved.urdf` dibuat otomatis oleh `run_rviz.sh` dan sengaja tidak diunggah karena berisi path khusus komputer masing-masing.

---

## 12. Pemecahan Masalah

| Gejala | Kemungkinan penyebab | Solusi |
|---|---|---|
| `ERROR: gnome-terminal tidak ditemukan` | `gnome-terminal` belum terpasang | `sudo apt install gnome-terminal`, atau gunakan cara manual 4 terminal |
| `ERROR: run_sim.sh untuk workspace ini sudah berjalan.` | Masih ada Gazebo dari sesi sebelumnya | Tutup jendela Gazebo lama (atau `pkill -f "gz sim"`), lalu jalankan ulang |
| Simulasi terhenti (*paused*) | Tombol pause di Gazebo tidak sengaja ditekan | Tekan **▶ Play** di pojok kiri bawah Gazebo |
| Robot tidak bergerak dan log navigasi menyebut TF hilang | `run_rviz.sh` (bridge dan TF) belum berjalan | Jalankan `run_rviz.sh` sebelum `run_nav.sh` |
| Robot tidak terlihat di RViz2 | `robot_state_publisher` belum siap | Tunggu beberapa detik atau jalankan ulang `run_rviz.sh` |
| `ros2: command not found` | ROS belum di-*source* | Jalankan `source /opt/ros/jazzy/setup.bash` |
| Tidak ada foto tersimpan | Node kamera tidak berjalan atau robot belum melewati waypoint 29–32 | Pastikan `run_camera.sh` aktif dan periksa `ros2 topic hz /camera/image_raw` |
| Perilaku aneh atau robot tersendat | Ada node ganda dari sesi sebelumnya | Tutup semua terminal, lalu jalankan ulang dari awal. Pastikan hanya ada satu instans setiap komponen |

---

## 13. Keterbatasan dan Pengembangan Berikutnya

| Keterbatasan | Usulan pengembangan |
|---|---|
| Pengaman hanya mengenali bola statis yang tercatat | Menambahkan sensor jarak (LiDAR) dan penghindaran rintangan umum |
| Deteksi hanya berdasarkan warna dan bentuk sederhana | Deteksi yang lebih tangguh terhadap pencahayaan, atau berbasis *machine learning* |
| Foto biru di `track_19` belum pernah tersimpan | Meneliti sudut pandang kamera pada titik tersebut dan menyesuaikan filter atau posisi waypoint |
| Hanya berjalan di simulasi | Menguji pada robot fisik |
