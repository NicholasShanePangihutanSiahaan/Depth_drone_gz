# Pengujian manual SLAM MID-360 di Jetson

Paket baru pada branch `lidar_test`, khusus tes darat. Drone tidak diterbangkan,
tidak di-arm, propeller dilepas, dan motor harus tidak dapat aktif. Program
tidak menggunakan MAVROS, FCU, GPS atau ground truth simulator. Gunakan Jetson
melalui NoMachine untuk melihat RViz, dengan dua terminal terpisah untuk log dan
menu pengujian. Driver Livox berjalan di terminal ketiga.

**Backend default adalah eksperimen**: ICP point-to-point dengan prediksi
rotasi IMU, keyframe, pencarian loop berdasarkan kedekatan pose, pencocokan dua
arah, dan optimasi pose graph SE(3). Ini bukan implementasi FAST-LIO/GLIM atau
LIO tightly coupled. Tidak ada deskew per titik, descriptor place recognition,
relocalisation global, atau covariance terkalibrasi. Posisinya adalah posisi
**pusat LiDAR**, belum pusat badan drone. Ini implementasi awal yang dapat
dijalankan/dievaluasi, bukan bukti akurasi hardware ataupun izin terbang.

Backend **BIEVR-LIO resmi** tersedia melalui launch terpisah. Backend ini memakai
deskew dan estimasi LiDAR–IMU upstream; lihat bagian
[BIEVR-LIO dan Gazebo headless](#backend-bievr-lio-dan-validasi-gazebo-headless).
Keterbatasan ICP pada paragraf di atas tidak menyatakan kemampuan BIEVR-LIO.

## Alur dan node

```text
driver Livox /livox/lidar → cloud_adapter (mid360_test) → /lidar_test/points
                                                        ↓
                                              cloud_preprocessor
                                                        ↓ /slam_test/points
/livox/imu ───────────────────────────────────→ lidar_imu_estimator
                                                        ↓
                                     odometry lokal + pose map + loop events
                                                        ↓
test_controller (menu) ─→ commands/ACK ──────────→ test_evaluator
                                                        ↓
                                             test_monitor + RViz
```

`slam_recorder` merekam kedua sumber raw dan topic hasil; jangan jalankan launch
`mid360_test` bersamaan karena adapter/topic analisisnya akan ganda. Satu driver,
satu sesi tes, satu menu kontrol dalam satu domain ROS.

| Topic | Tipe | Arti |
| --- | --- | --- |
| `/livox/lidar` | CustomMsg atau PointCloud2 | Pesan asli perangkat, direkam tanpa filter |
| `/livox/imu` | Imu | Gyro/accelerometer asli, direkam tanpa konversi |
| `/lidar_test/points` | PointCloud2 | Salinan driver untuk analisis, semua field PC2 dipertahankan |
| `/slam_test/points` | PointCloud2 | XYZ finite, range/box filter dan downsample untuk ICP |
| `/slam_test/self_removed_points` | PointCloud2 | Preview pantulan finite/nonzero di dalam bola self-filter |
| `/slam_test/body_sphere_marker` | MarkerArray | Posisi dan diameter bola dalam frame LiDAR asli |
| `/slam_test/odometry_local` | Odometry | Odometry kontinu, tidak dikoreksi oleh loop |
| `/slam_test/pose_map` | PoseStamped | Pose saat ini setelah koreksi graph |
| `/slam_test/estimator_status` | String JSON | Validitas tracking, kualitas ICP, timing, batas backend |
| `/slam_test/loop_events` | String JSON | REJECTED/ACCEPTED beserta bukti registrasi dan optimasi |
| `/slam_test/path_local` | Path | Riwayat pose lokal terukur, bounded 20.000 pose |
| `/slam_test/path_map` | Path | Keyframe yang direvisi menggunakan graph terbaru |
| `/slam_test/registered_points` | PointCloud2 | Scan terbaru ditransform ke map setelah registrasi |
| `/slam_test/map_points` | PointCloud2 | Peta keyframe terkoreksi untuk RViz |
| `/slam_test/follow_points` | PointCloud2 | Scan sehat dengan pose timestamp cocok di odom |
| `/slam_test/follow_status` | String JSON | Kesiapan tampilan mengikuti drone dan alasan penolakan |
| `/slam_test/follow_markers` | MarkerArray | Teks status dan bola badan untuk tampilan follow |
| `/slam_test/reference_markers` | MarkerArray | Penanda awal dan target yang dimasukkan operator |
| `/slam_test/commands`, `/slam_test/command_ack` | String JSON | Perintah menu dengan ID dan konfirmasi penerimaan |
| `/slam_test/test_state` | String JSON | Tahap, fase, hasil, dan kesiapan memulai |
| `/tf` | TFMessage | Rantai map/odom/LiDAR serta target kamera dan pose badan untuk follow |

`slam_odom` dan `slam_map` memakai sumbu awal yang dilevelkan terhadap gravitasi,
yaw awal lokal nol. `slam_lidar` memiliki sumbu LiDAR. Tidak ada TF palsu ke
`base_link`, tidak menimpa TF sistem lain. Pose yang hilang/basi tidak diterbitkan
sebagai pose baru. Covariance odometry diberi diagonal -1 sebagai penanda
**konvensi paket ini saja** untuk unknown; jangan diberikan ke FCU atau consumer
yang menganggapnya covariance fisik. Lihat `covariance_available: false` pada
status; belum tersedia estimasi ketidakpastian statistik.

## Instalasi dan build

Salin **kedua folder** `mid360_test` dan `mid360_slam_test` ke workspace Jetson.
Lokasi contoh berikut `~/mid360_ws`; sesuaikan dengan lokasi sebenarnya. Tidak
ada IP/SSH baru yang diasumsikan atau pemasangan remote yang dijalankan agen.
Dependensi Livox-SDK2/driver harus sudah terpasang seperti pada README mid360_test.

```bash
cd ~/mid360_ws
source /opt/ros/humble/setup.bash
source /home/palmbee1/palmbee_ws/src/ws_livox/install/setup.bash
sudo apt install python3-colcon-common-extensions python3-numpy python3-scipy \
  python3-yaml python3-pytest ros-humble-sensor-msgs-py ros-humble-nav-msgs \
  ros-humble-geometry-msgs ros-humble-diagnostic-msgs ros-humble-tf2-ros \
  ros-humble-visualization-msgs ros-humble-tf2-msgs \
  ros-humble-rosbag2-py ros-humble-rosbag2-storage-default-plugins \
  ros-humble-ros2bag ros-humble-rviz2
colcon --log-base log_slam_test build --base-paths mid360_test mid360_slam_test \
  --packages-select mid360_test mid360_slam_test \
  --build-base build_slam_test --install-base install_slam_test --symlink-install
source install_slam_test/setup.bash
```

Gunakan versi NumPy/SciPy apt Jetson/ROS Humble; tidak perlu library optimasi C++
atau GPU tambahan untuk backend awal ini. Kinerja real-time Jetson belum diuji.

## Konfigurasi sebelum perangkat digerakkan

```bash
cp mid360_slam_test/config/hardware.yaml ~/mid360_slam_hardware.yaml
nano ~/mid360_slam_hardware.yaml
```

Periksa pengaturan berikut berdasarkan data/perangkat nyata:

- `cloud_type`: default CustomMsg sesuai `msg_MID360_launch.py`. Untuk driver
  PointCloud2 gunakan `sensor_msgs/msg/PointCloud2`.
- Nama topic, nama publisher driver tunggal, dan frame cloud/IMU harus sesuai
  hasil `ros2 topic info -v` dan pesan asli. Default `livox_frame`.
- `acceleration_unit: g` sesuai kode upstream driver yang diperiksa. Jika driver
  nyata mengonversi ke SI, gunakan `m_s2`. Jangan mengubah ambang kalibrasi untuk
  menyembunyikan salah satuan.
- `imu_lidar_rotation_rpy_deg`: rotasi terukur IMU ke frame LiDAR. Nol hanya jika
  sumbu keluaran benar-benar sejajar. IMU diputar ke frame LiDAR secara numerik,
  bukan sekadar diganti labelnya. Tidak ada kompensasi lever arm translasi IMU.
- `mounting_confirmed: true` **setelah pemeriksaan** unit, frame, dan sumbu. Launch
  hardware sengaja menolak mulai jika konfirmasi konfigurasi belum diisi.
  Sensor harus kaku terhadap dudukan; mekanisme pitch/roll, jika ada, dipertahankan
  tetap selama tes. Program tidak mengasumsikan mount bergerak atau menggerakkannya.
- `exclusion_boxes_json`: default `[]` (tanpa mengarang dimensi drone). Contoh
  sintaks saja: `'[{"min":[-0.2,-0.2,-0.3],"max":[0.2,0.2,-0.1]}]'`.
  Isi hanya volume rangka/pegangan yang diukur dalam frame sensor. Jangan pakai
  radius besar untuk menghapus badan operator dan menghilangkan objek nyata.
- `imu_cloud_same_clock` hanya true jika cloud/IMU benar-benar dari clock driver
  yang sama. `timestamps_synchronized` default false: tidak mengklaim latency
  akuisisi dengan mengurangkan jam perangkat dan host yang berbeda.
- Isi serial, mounting_notes, operator_notes, dan ketidakpastian pengukuran.

### Tampilan mengikuti posisi drone dengan acuan gravitasi

Hardware kini memakai `rviz_view:=follow` secara default. Fixed Frame adalah
`slam_odom`, dan kamera Orbit menargetkan `slam_test_follow`. Frame target ini
mengikuti **posisi pusat badan yang diukur**, dengan rotasi identitas terhadap
odom. Jadi kamera mengikuti perpindahan tanpa ikut roll/pitch/yaw drone.
Sumbu `slam_test_drone_body` menunjukkan orientasi badan yang sebenarnya
diestimasi, termasuk koreksi mounting pitch 20 derajat. Tidak ada model dimensi
drone yang dikarang; sumbu dan bola digunakan sebagai representasi pusat drone.

```bash
# Setelah build/source workspace dan memverifikasi konfigurasi hardware:
ros2 launch mid360_slam_test hardware_test.launch.py rviz_view:=follow
```

Diamkan perangkat selama kalibrasi IMU awal sampai tracking siap, lalu gerakkan
perlahan. Tanah horizontal seharusnya tetap level terhadap bidang XY walau drone
dimiringkan, **selama estimasi orientasi sehat**. Jangan mulai dengan perangkat
bergerak. Acuan gravitasi berasal dari accelerometer saat kalibrasi; orientasi
berikutnya dari backend ICP dengan prediksi IMU yang sudah ada. Ini bukan
penambahan continuous gravity fusion, jaminan bebas drift, atau bukti akurasi
hardware. Yaw relatif terhadap awal, tanpa magnetometer/GPS.

Node pasif `follow_view` mencocokkan `/slam_test/points` dengan pose **lokal**
dari `/slam_test/estimator_status` pada timestamp yang sama (toleransi pembulatan
JSON 1 mikrodetik). Cloud ditransformasikan ke odom pada waktu akuisisinya;
pose berbeda waktu tidak dipakai. Batas usia callback memakai
`estimator_timeout_s`, bukan selisih jam hardware yang belum disinkronkan.
Pemakaian odom lokal menghindari lompatan kamera akibat optimasi loop map.
Raw bag, frame sumber, dan perhitungan SLAM tidak diubah oleh tampilan.

Output tambahan:

- `/slam_test/follow_points`: cloud yang sudah ditransformasikan ke `slam_odom`.
- `/slam_test/follow_status`: JSON valid/reason, sumber orientasi, dan latency
  callback cloud sampai proses tampilan (bukan latency sensor-ke-layar).
- `/slam_test/follow_markers`: bola badan dan teks TRACKING/NOT READY di RViz.
- TF dinamis `slam_odom -> slam_test_follow` (translasi saja) dan
  `slam_odom -> slam_test_drone_body` (pose badan).
- `follow_view_status.json`: status terakhir pada direktori sesi. Cloud dan
  status tambahan juga direkam oleh recorder sesi.

Saat lokalisasi tidak sehat, guard menolak sumber, atau pasangan cloud/pose
basi, cloud live dikosongkan, bola disembunyikan, dan teks menjadi NOT READY.
TF terakhir tidak diprediksi atau dibuat seolah valid; sumbu/kamera dapat
tertahan pada lokasi terakhir. Periksa status sebelum melanjutkan pengukuran.
GUI dan akurasi level saat gerak cepat tetap perlu diverifikasi pada Jetson.

Untuk membuka tampilan ini pada sesi yang sudah berjalan:

```bash
ros2 run rviz2 rviz2 -d "$(ros2 pkg prefix mid360_slam_test)/share/mid360_slam_test/config/follow_view.rviz"
```

### Filter bola berpusat di badan drone, untuk LiDAR pitch-down

Pilihan `rviz_view:=drone` memakai `drone_view.rviz`, dengan Fixed Frame
`slam_test_drone_view`. TF statis dari frame tampilan ini ke `livox_frame`
menggunakan rotasi pitch +20 derajat (mount menunduk). Asal frame tampilan tetap
di pusat LiDAR; ini bukan posisi pusat badan drone atau output lokalisasi.
Dengan drone level, lantai horizontal semestinya terlihat level. Kemiringan
badan drone saat dipegang tetap terlihat; TF mounting bukan kompensasi gravitasi
dari IMU atau SLAM. Roll/yaw mounting diasumsikan nol dalam konfigurasi ini.

`publish_drone_view_tf: true` mengaktifkan TF pada konfigurasi hardware.
Jangan menjalankan publisher TF lain untuk child `livox_frame` bersamaan.
Mode replay default tidak menerbitkan TF ini; untuk tampilan drone saat replay,
aktifkan parameter tersebut dan gunakan pitch mounting sesuai rekaman.

Pilihan RViz pada launch:

```bash
# Hardware: kamera mengikuti posisi, orientasi tetap terhadap odom (default)
ros2 launch mid360_slam_test hardware_test.launch.py rviz_view:=follow
# Alternatif: tampilan ikut orientasi badan drone
ros2 launch mid360_slam_test hardware_test.launch.py rviz_view:=drone
# Tampilan peta dan lintasan SLAM
ros2 launch mid360_slam_test hardware_test.launch.py rviz_view:=slam
# Frame lokal LiDAR tanpa koreksi tampilan
ros2 launch mid360_slam_test hardware_test.launch.py rviz_view:=lidar
```

Pilih satu launch untuk satu sesi. Untuk membuka tampilan tambahan pada sesi
yang sudah berjalan, gunakan `ros2 run rviz2 rviz2 -d
$(ros2 pkg prefix mid360_slam_test)/share/mid360_slam_test/config/drone_view.rviz`.
Data cloud dan definisi bola tetap dalam frame sensor asli; RViz memakai TF
untuk menampilkan keduanya secara konsisten. Ini tidak meratakan peta SLAM;
orientasi awal peta SLAM tetap bergantung inisialisasi estimator.

Nilai hardware berikut diberikan operator. Konfigurasi replay tetap terpisah;
sesuaikan dengan mounting yang digunakan saat perekaman:

```yaml
body_sphere_filter_enabled: true
lidar_mount_pitch_down_deg: 20.0
body_sphere_center_mode: lidar_coordinates
body_sphere_center_lidar_cm: [0.0, 0.0, -16.0]
body_sphere_radius_cm: 44.0
```

Pusat drone berada **16 cm pada sumbu Z negatif lokal LiDAR** pada mounting
pitch-down **20 derajat**. Pusat bola dalam meter adalah **(0, 0, -0.16)**.
Radius sebelumnya 29 cm ditambah 15 cm menjadi **44 cm**. Pusat diberikan
langsung dalam frame sensor: **tidak dirotasi lagi menggunakan pitch**.
Pengukuran ini menggantikan offset a/b sebelumnya. Pitch tetap dicatat sebagai
informasi mounting; filter tidak meratakan cloud atau mengubah extrinsic IMU.

Titik dengan jarak Euclidean dari pusat bola <= radius diabaikan oleh SLAM.
Filter aktif pada konfigurasi hardware; default node dan replay tetap nonaktif.
Restart sesi setelah perubahan agar satu peta tidak mencampur konfigurasi filter.
Parameter pusat harus tiga koordinat finite dalam cm dan radius aktif harus >0.

Untuk kompatibilitas data lama, mode `body_offset` masih mendukung
`drone_center_a_cm` dan `drone_center_b_cm` dalam sumbu badan (+X depan, +Y kiri,
+Z atas), dengan rumus `Ry(-pitch) @ [-b,0,-a]`. Mode itu **tidak digunakan**
oleh konfigurasi hardware saat ini. Mode `lidar_coordinates` mengabaikan a/b.

Filter bola bekerja sebelum exclusion boxes dan downsampling. Titik di luar
bola tetap harus lolos filter range/tag yang sudah dikonfigurasi. Metrik
`sphere_removed_points` adalah jumlah titik yang lolos range/tag lalu dihapus
oleh bola; `sphere_preview_points` termasuk pantulan finite/nonzero di dalam
bola yang mungkin juga dihapus oleh range gate. Preview tidak menyertakan zero
return. Data raw pada rosbag dan `/lidar_test/points` tidak diubah.

`body_sphere_filter.json` menyimpan input dan pusat yang dihitung. Diagnostik
`/slam_test/preprocessing` mencatat pengaturan serta jumlah titik yang dihapus.
Untuk mengecek bola sebelum menilai SLAM, buka RViz tambahan:

```bash
ros2 run rviz2 rviz2 -d ~/mid360_ws/mid360_slam_test/config/self_filter.rviz
```

Fixed Frame `livox_frame`, atau frame sumber nyata jika berbeda. Cloud hasil
filter hijau, titik di dalam bola merah, bola transparan oranye. Aktifkan raw
returns untuk perbandingan. Letakkan papan **di luar batas bola**, dengan jarak
masih dalam range gate, dan pastikan titiknya tetap hijau. Jangan menganggap
preview ini segmentasi semantik bagian drone: semua objek di dalam bola akan
terhapus, termasuk objek lingkungan yang terlalu dekat.

Bola besar dapat menghapus ruang di antara lengan drone beserta objek nyata.
Karena itu ukur radius secukupnya dan verifikasi di RViz; parameter berasal dari
informasi operator, bukan perkiraan dari foto. Titik terhapus adalah data yang diabaikan, **bukan bukti ruang bebas**.
Area lingkungan yang tertutup penyangga/kabel tidak dapat dikembalikan dengan
filter; penyelesaian halangan optik tetap melalui penataan mekanis.

Gates algoritma pada YAML adalah **heuristik awal tes meja**, bukan angka aman
atau spesifikasi akurasi. Contohnya overlap .55, residual ICP .12 m, kandidat loop
radius 1 m, minimum 12 keyframe/4 m perjalanan/10 detik. Loop perlu overlap dua
arah .75 dan residual .08 m; koreksi besar di luar gate ditolak. Default keyframe
maksimal 160 untuk membatasi memori/optimasi. Batas tersebut mungkin menghalangi
closure yang benar atau menerima kecocokan salah; wajib ditinjau pada log/peta.
Loop candidate dicari berdasarkan posisi estimasi, sehingga drift > radius
pencarian tidak akan dipulihkan secara global.

**Batas kelulusan akurasi default -1 (belum ditentukan).** Ukuran error tetap
dihitung, tetapi hasil NOT TESTED jika tidak ada gate yang dikonfigurasi. Isi
`max_position_error_m`, `max_angle_error_deg`, `max_stationary_drift_m`, dan
`max_stationary_orientation_deg` sesuai kebutuhan dan ketelitian acuan ukur.
Isi `reference_uncertainty_m/deg` jika diketahui. PASS berarti hanya gates yang
ditampilkan dalam hasil terpenuhi; bukan sertifikasi seluruh kemampuan SLAM.

## Menjalankan melalui NoMachine

Pada **semua terminal** gunakan environment/domain sama, contoh domain 102:

```bash
source /opt/ros/humble/setup.bash
source /home/palmbee1/palmbee_ws/src/ws_livox/install/setup.bash
source ~/mid360_ws/install_slam_test/setup.bash
export ROS_DOMAIN_ID=102
export ROS_LOCALHOST_ONLY=1
```

1. Terminal driver: jalankan **satu** `ros2 launch livox_ros_driver2 msg_MID360_launch.py`.
   Pastikan cloud+IMU benar-benar terbit sebelum tahap berikutnya. Profil Ethernet
   `mid360-test` pada Jetson pengguna sebelumnya memakai host 192.168.1.5 dan
   LiDAR 192.168.1.163; verifikasi lagi pada perangkat saat digunakan. Jangan
   menjalankan MID360s/driver workspace lain bersamaan.
2. Letakkan drone diam di dudukan stabil, propeller dilepas. Gunakan operator
   kedua untuk menu saat drone dibawa; jangan mengetik sambil memegang drone.
3. Terminal log:

```bash
cd ~/mid360_ws
ros2 launch mid360_slam_test hardware_test.launch.py \
  config:=$HOME/mid360_slam_hardware.yaml rviz:=true
```

4. Tunggu kalibrasi IMU dan status TRACKING. Terminal kontrol:

```bash
ros2 run mid360_slam_test test_controller
```

Menu menyediakan Enter mulai/selesai, `e` edit referensi, `n` berikutnya, `r`
ulangi, `s` lewati, `p` perbarui, `q` akhiri sesi. Enter pada READY meminta
konfirmasi `ya` bahwa referensi fisik diukur dan operator siap. Pesan ACK
mengonfirmasi perintah diterima; jangan bergerak sebelum ACK berhasil.

Tidak ada peralihan ke gerak otomatis. Fase:
`READY → RUNNING → FINISHING/WAIT_LOOP → REVIEW → READY berikutnya`.
Tes diam selesai berdasarkan durasi. Perpindahan/rotasi selesai setelah operator
menekan Enter dan estimasi kembali stabil. Stabilisasi awal/akhir menggunakan
jendela pose lokal yang segar; bukan bukti operator berada tepat di penanda.
Recorder tetap merekam ketika persiapan dan antar tahap.

Loop menunggu `loop_wait_s` setelah operator menandai sudah kembali. Kejadian
loop yang diterima selama perjalanan tahap juga dicatat, karena pengenalan bisa
terjadi sedikit sebelum kaki operator tepat di penanda. Delay terhadap tanda
kembali bisa negatif. Untuk tahap ini harus ada accepted event sejak mulai,
tidak boleh memakai loop lama dari tahap sebelumnya. Tanpa accepted event tes
deteksi loop FAIL, meskipun posisi akhir mendekati nol.

## Tahap dan prosedur ukur

| Tahap | Referensi default dan prosedur |
| --- | --- |
| stationary | Diam di dudukan 30 detik; jangan dipegang |
| forward/backward | Perpindahan +1/-1 m pada X saat tahap dimulai; jalur diberi penanda |
| left/right | +1/-1 m pada Y sensor; Y positif kiri |
| up/down | +0.5/-0.5 m pada Z sensor; pertahankan sensor level |
| rotation | +360° berlawanan jarum jam dilihat dari atas; boleh edit -360 untuk searah |
| loop_closure | Keliling pohon/ruangan, kembali ke posisi, tinggi DAN orientasi awal |

Default jarak adalah contoh target yang **harus dikonfirmasi/diubah berdasarkan
penanda fisik**, bukan hasil yang diambil dari SLAM. Perpindahan dihitung relatif
orientasi sensor saat tahap dimulai; sensor sebaiknya level saat pengukuran arah
horizontal/vertikal. Acuan evaluasi tahap di-reset, estimator/peta **tidak**.
Tidak wajib kembali ke origin global antartahap, tetapi pengulangan menggunakan
penanda yang sama membuat hasil lebih dapat dibandingkan.

Rotasi memakai accumulated yaw yang di-unwrap (bukan hanya yaw akhir -180..180).
Pergerakan yang terlalu cepat atau celah pose dapat membuat akumulasi ambigu;
tracking/dropout/reset menggagalkan tahap. Untuk putaran terukur gunakan dudukan
putar; mengayunkan drone menghasilkan perpindahan pusat LiDAR yang nyata.

Loop keliling pohon: pilih lingkungan dengan beberapa objek tetap yang berbeda,
bukan hanya batang simetris/daun bergerak. Jaga tumpang tindih pengamatan dan
kecepatan rendah. Jangan menjanjikan closure di kebun dengan pohon mirip; matching
ICP lokal dapat salah mengasosiasikan lingkungan berulang. Periksa peta dan
referensi independen setelah koreksi.

## Tampilan realtime

```text
Time = 25.2 s | Test = forward | Phase = RUNNING | Tracking = TRACKING | Position = [0.620, 0.010, 0.000] m | RPY = [0.0, 0.1, 0.2] deg | Loop count = 0 | Reason = registered
Loop = ACCEPTED | Keyframes = 35->1 | Reason = registered_and_graph_optimised
```

Angka contoh bukan hasil hardware. CSV menambahkan kecepatan, perpindahan tahap,
akumulasi yaw, pose map dan timing. RPY adalah orientasi LiDAR; belum drone body.
Kecepatan diperoleh dari beda pose LiDAR, bukan integrasi percepatan tanpa koreksi.
IMU hanya dipakai untuk inisialisasi gravitasi/bias dan prediksi rotasi ICP.

Pada pilihan `rviz_view:=slam`: Fixed Frame `slam_map`; scan terbaru cyan, peta keyframe,
lintasan lokal oranye dan lintasan keyframe terkoreksi hijau, TF sensor serta
penanda operator. Peta/path keyframe diperbarui setiap 2 detik default, scan
terdaftar diterbitkan setiap hasil estimasi. Raw cloud tetap tersedia untuk
debug frame sensor. GUI belum diverifikasi visual pada Jetson.

Ketika LOST, estimasi dilatch; bukan relocalisation otomatis. Hentikan sesi,
periksa masalah, mulai sesi baru dari keadaan diam. Jangan meneruskan tahap
dengan pose lama. Pelanggaran timing/sumber/kalibrasi ditulis pada reason.

## Rekaman dan evaluasi hasil

Folder baru `reports/slam_test/hardware_<waktu>_<id>`:

```text
raw_bag/                    # pesan asli, hasil, TF, perintah dan ACK
configuration.yaml          # salinan config yang dipakai
code_manifest.json          # versi Git jika ada dan hash source
slam_session.json
slam_readings.log / slam_readings.csv
test_events.jsonl / test_results.json
loop_events.jsonl / recorder_status.json
resources.jsonl             # load, memory, thermal dan CPU ticks host
runtime_summary.json        # p50/p95/max timing dari jendela maksimal 4096 sampel
estimator_final.json
keyframe_poses.npz           # local + map, timestamp
keyframe_clouds.npz / map_points.npy
```

`q` pada menu menutup pengujian tahap; kemudian Ctrl+C pada terminal launch
untuk menutup recorder dan menyimpan peta. Jangan mematikan proses paksa jika
masih menulis. RawRecorder tidak menjamin hilangnya UDP sebelum driver atau DDS
sebelum callback dapat dideteksi. Overflow/error disk = FAIL, tidak disembunyikan.
Periksa `closed`, `dropped_by_recorder`, dan jumlah pesan sumber pada status
recorder. Bag asli menyimpan invalid return; filter hanya pada salinan analisis.

Evaluasi mencatat error vektor perpindahan terhadap referensi, perubahan posisi
dan orientasi maksimum/RMS saat diam, endpoint drift m/menit, accumulated yaw
dan error sudut. Loop mencatat local endpoint error **sebelum koreksi graph**,
map endpoint setelah koreksi, event/correction dan optimasi. Start anchor map
direvisi menggunakan graph solusi yang sama dengan endpoint supaya tidak
membandingkan dua revisi peta berbeda. Koreksi loop dapat memengaruhi pose lama.
ACCEPTED berarti lulus gate geometri dan optimasi, **bukan bukti independen**
bahwa tempatnya benar. Endpoint yang dekat nol sendiri tidak menjadi event loop.

Semua percobaan ulang disimpan; status keseluruhan menggunakan percobaan terakhir
per tahap, dengan riwayat gagal tetap tersedia. Lewati = NOT TESTED. Tanpa data
tidak boleh PASS. Akurasi seluruh lintasan/ATE/RPE tidak dihitung karena belum ada
ground truth kontinu. Referensi manual hanya menguji titik akhir dan kondisi diam.

Tidak ada planner/kontrol/FCU pada tes ini. Timing `processing_ms` adalah backend
ICP/graph, queue adalah antrean sejak cloud preprocessed diterima, preprocessing
terpisah. Ini bukan latency sensor-ke-gerak drone. Clock source vs wall tetap
dibedakan; CPU ticks/load adalah agregat host, bukan utilisasi per node.
CPU utilization dihitung dari selisih tick host antarsampel; mencakup seluruh
aplikasi termasuk RViz/NoMachine. Timing peta visual/serialisasi hasil tidak
termasuk pada timer backend; jangan menjumlahkan maksimum tahap yang tidak berkorelasi.

## Replay

Gunakan domain lain dan config replay yang cocok tipe pesan bag. Launch analisis
dahulu lalu **putar hanya topic sumber**, agar keluaran SLAM lama tidak bercampur
dengan estimator baru:

```bash
export ROS_DOMAIN_ID=104
export ROS_LOCALHOST_ONLY=1
ros2 launch mid360_slam_test replay_test.launch.py rviz:=true
```

Terminal kedua, environment sama:

```bash
ros2 bag play /PATH/SESI/raw_bag --clock --rate 1.0 \
  --topics /livox/lidar /livox/imu
```

Replay dapat dianalisis ulang melalui menu, tetapi input operator replay bukan
pengukuran fisik baru. Pause/seek/loop dapat menggagalkan integrasi dan tahap;
restart dari awal yang diam. Rekaman awal harus memuat kalibrasi diam.

## Tes software dan keterbatasan

```bash
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=mid360_test:mid360_slam_test \
  python3 -m pytest -q -p no:cacheprovider mid360_slam_test/test/test_estimator.py \
  mid360_slam_test/test/test_evaluation.py
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=195 ROS_LOCALHOST_ONLY=1 ROS_LOG_DIR=/tmp/mid360_slam_ros_logs
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=mid360_test:mid360_slam_test:$PYTHONPATH \
  python3 -m pytest -q -p no:cacheprovider mid360_slam_test/test/test_slam_ros.py
```

Smoke test **paket terpasang, antarproses** setelah source install overlay:

```bash
python3 mid360_slam_test/test/check_launch.py
```

Script tersebut hanya menggunakan fixture sintetis mode replay pada domain
localhost 196, menyimpan hasil di `/tmp`, menjalankan tahap diam dan menguji
loop dari lintasan sintetis. Pastikan domain 196 tidak dipakai sesi lain. Script
tidak membuka GUI atau mengakses LiDAR asli.

Tes data sintetis memeriksa ICP rigid motion, rotasi penuh, loop benar-benar
dioptimasi, penolakan loop palsu/geometri buruk, graph correction terpisah dari
odom, perpindahan referensi lokal, timestamp, reset, dropouts, repeat/skip,
ACK idempotent, dan sensor→hasil→bag. Bukan bukti akurasi perangkat asli.

No deskew berarti gerak di dalam scan dapat mengaburkan objek dan merusak matching.
Tidak ada rejection operator dinamis/daun bergerak secara semantik. Geometri
planar atau berulang dapat degenerat meski residual ICP kecil. ICP covariance
belum tersedia, reset tracking otomatis tidak didukung. Kondisi ini dicatat
sebagai batas, bukan diganti dengan ground truth atau pose sintetis pada hardware.

Dasar implementasi: hubungan odometry edge/loop constraint/pose graph pada
[Open3D multiway registration](https://www.open3d.org/docs/release/tutorial/pipelines/multiway_registration.html),
optimasi [SciPy least_squares](https://docs.scipy.org/doc/scipy/reference/generated/scipy.optimize.least_squares.html).
Implementasi lokal tidak mereproduksi klaim performa metode lain. Hasil software
dan tahap hardware yang belum diuji ada pada `VALIDATION.md`.

## Backend BIEVR-LIO dan validasi Gazebo headless

BIEVR-LIO tersedia sebagai backend **pilihan**, terpisah dari ICP eksperimen.
Hasil validasi 25 November 2026 dicatat pada `VALIDATION.md`; PASS simulasi tidak
menyatakan hardware siap terbang.
Source resmi dipin ke commit `2306022e341e98ce84244f92ba7d26f047b41dbc`.
FAST-LIO2 belum diintegrasikan: repository resmi yang direkomendasikan masih
memerlukan pemilihan port ROS 2/MID-360 yang diverifikasi. BIEVR dipilih dahulu
karena memiliki antarmuka ROS 2 resmi. Tidak ada node FCU, arming, atau misi
penerbangan pada launch baru.

Aliran program:

```text
raw LiDAR + raw IMU -----> recorder (pesan asli tetap utuh)
          |
          v
bievr_input_bridge -- self-filter, waktu tiap titik, g -> m/s²
          |
          v
BIEVR-LIO resmi (deskew + estimasi LiDAR/IMU)
          |
          v
bievr_output_adapter -- pasangan cloud/odom akhir scan, transform IMU -> LiDAR
          |
          +--> monitor + evaluator + follow_view + recorder
```

`/bievr_test/lidar` memakai XYZ/intensity/t, dengan `t` uint32 nanodetik relatif
header, disalin dari waktu sensor asli. Informasi waktu **tidak** dibuat dari
urutan titik atau frekuensi scan. `/bievr_test/imu` memakai m/s² dan rad/s;
orientasi identitas driver tidak dianggap pengukuran orientasi. Seluruh input
mentah tetap disimpan sebelum konversi/filter. Bridge menunggu kalibrasi diam
sebelum meneruskan IMU dan cloud ke backend. BIEVR kemudian melakukan
inisialisasinya sendiri; tetap diam sampai tracking siap.

Pose native BIEVR berada di pusat **IMU**, timestamp **akhir scan**. Adapter
menghitung `T_WORLD_LIDAR = T_WORLD_IMU @ T_IMU_LIDAR`, termasuk lever arm pada
kecepatan. Cloud terdaftar dan odometry harus mempunyai timestamp yang sama dan
cocok dengan scan yang benar-benar diteruskan bridge. Cloud untuk follow_view
adalah hasil deskew pada akhir scan, bukan cloud awal yang ditempeli pose baru.
Frame `slam_odom` memakai datum yang sama dengan `bievr_odom` melalui TF identity
tercatat; itu tidak memperbaiki ketidakselarasan sensor. `slam_map` pada backend
ini hanyalah alias odom, tanpa koreksi loop.

**Batas penting:** antarmuka upstream yang dipin belum menerbitkan status
konvergensi/kualitas registrasi atau covariance terkalibrasi. Status TRACKING
adapter berarti pasangan output segar, finite, frame/sumber/timestamp cocok,
dan lolos gate loncatan pose; bukan sertifikat kualitas estimasi internal.
Log menyebut `quality_not_exposed`. Kehilangan output/input atau loncatan pose
setelah tracking dikunci LOST dan memerlukan sesi baru. Loop closure **belum
tersedia**; tahap tersebut otomatis NOT TESTED dengan alasan backend tidak
mendukungnya. Kembali ke titik awal tidak dibuat menjadi event loop.

### Instalasi backend terisolasi

Di Jetson, gunakan terminal SSH dengan ROS Humble dan **overlay Livox yang sudah
terbukti bekerja**. Hindari mencampur workspace driver lama dan DTETI.

```bash
source /opt/ros/humble/setup.bash
source /home/palmbee1/DTETI-WS/vslam-stress/src/ws_livox/install/local_setup.bash
export PYTHONNOUSERSITE=1
sudo apt install build-essential cmake git python3-colcon-common-extensions \
  libeigen3-dev libtbb-dev libyaml-cpp-dev ros-humble-rosbag2-cpp \
  ros-humble-rosbag2-storage
cd ~/mid360_test_ws
bash mid360_slam_test/scripts/build_bievr_backend.sh
```

Script membangun Ceres 2.2.0 dengan static PIC/miniglog dan BIEVR di
`~/mid360_bievr_backend`, tanpa sudo, tanpa mengganti library Python/Ceres sistem.
Jumlah job default 2, atur `BIEVR_BUILD_JOBS=1` bila RAM build terbatas.
Prefix bisa diubah melalui `BIEVR_WORKSPACE`. Source dependency yang sudah ada
namun berbeda commit/berubah akan ditolak, bukan di-reset. Script menghasilkan
manifest commit yang diverifikasi launch. Kemudian build ulang dua package tes:

```bash
source ~/mid360_bievr_backend/install/setup.bash
cd ~/mid360_test_ws
colcon --log-base log_slam_test build --base-paths mid360_test mid360_slam_test \
  --packages-select mid360_test mid360_slam_test --build-base build_slam_test \
  --install-base install_slam_test --symlink-install
source install_slam_test/local_setup.bash
```

### Hardware: konfirmasi yang belum boleh diasumsikan

Salin `config/bievr_hardware.yaml` ke file konfigurasi operator. Dua flag awal
`mounting_confirmed` dan `lio_extrinsics_confirmed` sengaja false. Isi **extrinsic
internal** `lio_T_imu_lidar_translation_m` dan
`lio_T_imu_lidar_rotation_rpy_deg` dari data pabrikan/kalibrasi sensor yang benar.
Nol adalah placeholder, bukan hasil pengukuran. Pitch mount 20 derajat dan pusat
bola Z=-16 cm tidak boleh dipakai sebagai extrinsic internal tersebut.

PointCloud2 Livox yang diverifikasi pada source upstream memakai `timestamp`
FLOAT64 berisi waktu absolut nanodetik. Fork driver dapat berbeda: periksa
field dan nilai aktual terlebih dahulu. Default `lio_pc2_time_encoding` adalah
`absolute_nanoseconds`, bukan tebakan otomatis. Tersedia pula
`absolute_seconds`, `relative_nanoseconds`, dan `relative_seconds`; konfigurasi
yang tidak cocok akan ditolak. `CustomMsg` menggunakan timebase/offset_time asli.
Rosbag XYZ-only tanpa waktu tiap titik tidak cukup untuk uji deskew LIO.

Hentikan launch ICP lama sebelum menjalankan backend baru. Pertahankan satu
driver. Setelah konfigurasi diperiksa, semua terminal pada mesin Jetson memakai
ROS_DOMAIN_ID dan ROS_LOCALHOST_ONLY yang sama:

```bash
export ROS_DOMAIN_ID=102 ROS_LOCALHOST_ONLY=1 PYTHONNOUSERSITE=1
ros2 launch mid360_slam_test bievr_hardware_test.launch.py \
  config:=$HOME/mid360_bievr_hardware.yaml rviz:=false
```

Menu tetap `ros2 run mid360_slam_test test_controller`. RViz dapat dibuka dari
NoMachine dengan `follow_view.rviz` setelah source overlay yang sama. Raw bag,
konfigurasi, manifest kode, trajectory TUM, log terminal, dan hasil evaluator
berada pada folder sesi yang dicetak saat startup. Jangan menjalankan dua
backend dalam domain yang sama. Gate hardware tetap menolak simulation time,
topic simulator, dan sumber sensor yang tidak disetujui.

### Simulasi: headless, tanpa menjalankan loop misi lama

Hanya membutuhkan Gazebo Harmonic (`gz sim 8`), Python bindings
`gz.transport13`/`gz.msgs10`, ROS Humble, dan backend yang sudah dibuild. Tidak
memakai SITL, MAVROS, GPS, atau ArduPilot. World dan rig sensor khusus berada di
`config/bievr_validation.sdf`. Posisi simulator hanya masuk file audit dan topic
`/simulation/reference_odom`; script memeriksa subscription estimator agar tidak
menerima referensi ini. Rig diberi perintah kecepatan **hanya melalui transport
Gazebo**. Tidak ada publisher setpoint drone nyata.

```bash
source /opt/ros/humble/setup.bash
source ~/mid360_bievr_backend/install/setup.bash
source ~/mid360_test_ws/install_slam_test/local_setup.bash
export PYTHONNOUSERSITE=1
cd ~/mid360_test_ws
python3 mid360_slam_test/scripts/run_bievr_gazebo.py \
  --stationary-only --output reports/slam_test/bievr_stationary_01
# Setelah uji diam lolos, gerakan terukur lengkap:
python3 mid360_slam_test/scripts/run_bievr_gazebo.py \
  --output reports/slam_test/bievr_motion_01
```

Kedua perintah selalu memakai server Gazebo `-s --headless-rendering`, tidak
membuka GUI atau RViz. Partition dibuat unik; ROS domain pengujian 197 dan domain
tes unit 198 harus khusus untuk tes ini. Semua proses yang dibuat script akan
ditutup saat selesai/gagal. Folder output harus baru agar hasil lama tidak
tertimpa. Gerakan mencakup diam, maju/mundur, kiri/kanan, naik/turun, yaw 360°,
pitch, dan kembali diam. Report `result.json` berisi error posisi/orientasi
p50/p95/maksimum per fase, jumlah pesan, status recorder, dan keterbatasan.
`reference.jsonl` dan `accuracy.jsonl` memungkinkan pemeriksaan ulang. Hanya yaw
awal dan translasi yang disejajarkan untuk evaluasi; error roll/pitch tidak
"diratakan" memakai ground truth. Gerakan referensi berasal dari odometry
Gazebo aktual, bukan diasumsikan sama dengan perintah.

Gate awal fixture adalah error posisi maksimum 15 cm dan orientasi 3 derajat:
regression gate skala tiga pixel peta 5 cm, **bukan batas aman penerbangan**.
Keduanya dapat dikonfigurasi dengan `--position-limit-m` dan
`--angle-limit-deg`. Fase tanpa sampel estimasi yang cukup tidak bisa PASS.

**Keterbatasan simulasi:** LiDAR adalah ray grid reguler, 360x16 sampel dengan
FOV nominal -7..52 derajat, noise range 1 cm, bukan pola nonrepetitif MID-360.
Seluruh ray dalam satu scan dicapture serentak. Exception `t=0` hanya diizinkan
pada mode `simulation` yang memakai simulation time; hardware/replay menolaknya.
Karena itu PASS Gazebo belum memvalidasi deskew rolling acquisition nyata,
kalibrasi fisik, driver Ethernet, beban/suhu Jetson, atau keselamatan terbang.

Untuk menyertakan injeksi hilangnya aliran cloud pada tes headless, gunakan:

```bash
python3 mid360_slam_test/scripts/run_bievr_gazebo.py --dropout-test \
  --output reports/slam_test/bievr_motion_dropout_01
```

Injeksi hanya menahan publikasi cloud ROS simulator selama empat detik; clock
serta IMU tetap berjalan. Gate memeriksa estimator invalid dan cloud follow
terakhir kosong. Ini tidak memutus Ethernet, sensor, atau FCU fisik.
Script juga memeriksa gerakan acuan aktual: translasi harus mencapai sekurangnya
70% jarak nominal fase, yaw harus mendekati 360° (toleransi 10°), dan fase pitch
harus benar-benar berubah sekurangnya 12°. Jadi dunia yang gagal bergerak tidak
dapat menghasilkan PASS hanya karena estimator tetap diam.

`pipeline_callback_to_result_wall_ms` pada report mengukur callback input bridge
sampai pasangan output backend diproses adapter menggunakan monotonic clock
pada host yang sama. Waktu akuisisi sensor, jaringan/driver sebelum callback,
dan rendering GUI tidak termasuk. Timing internal BIEVR per tahap tersedia di
log upstream sebagai count/mean/std/min/max; p50/p95 tahap internal tidak
diterbitkan dan tidak dikarang. Planner/kontrol/setpoint FCU tidak dijalankan.

Untuk replay rekaman hardware, gunakan `bievr_replay_test.launch.py` dengan
salinan config replay yang berisi extrinsic/unit/encoding sesuai rekaman, pada
ROS domain lain dari driver hardware aktif. Putar **hanya** topic LiDAR dan IMU
asli menggunakan `ros2 bag play ... --clock --topics /livox/lidar /livox/imu`.
Jangan memutar ulang TF atau status estimator lama ke domain uji baru. Rekaman
Gazebo dengan waktu serentak hanya dapat diputar pada launch **simulation**,
dengan allowlist publisher disesuaikan menjadi `rosbag2_player`; exception
timing tersebut tetap dilarang pada replay hardware.
