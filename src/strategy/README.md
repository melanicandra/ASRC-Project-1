# strategy

Paket khusus percobaan robot asli, dikembangkan terpisah dari seluruh program Gazebo/RViz di simulation.
Isi awal disalin dari versi algoritma yang sama, tetapi setiap berkas source dan konfigurasi berdiri sendiri. Mengubah strategy tidak mengubah simulation, dan sebaliknya.
Petunjuk topic dan menjalankan hardware: [README workspace](../../README.md).

- `scripts/vision`: deteksi bola/box OpenCV, preview dan JPG berurutan biru lalu hijau.
- `scripts/vision_follow`: misi gerbang, foto, celah dan docking memakai kamera + IMU.
- `scripts/image_servo.py`: fitur dan pelacakan gerbang dari gambar.
- `scripts/gap_assist.py`: dua pandu lokal perpindahan foto dan tiga titik bantuan celah, memakai odometri roda + IMU.
- `scripts/keyboard`, `move`, `camera`: kontrol manual, gerak berjangka, viewer OpenCV.
- `config/autonomous.yaml`: konfigurasi khusus robot asli;
- `launch/autonomous.launch.py`: percobaan robot asli tanpa Gazebo; `a.launch.py`/`b.launch.py`: pilihan sisi lapangan.
- `tests`: pengujian deteksi, keyboard, bantuan lokal dan pengaman autonomous tanpa Gazebo.

Kecepatan utama 0,10 m/s. Mode bantuan/pendekatan melambat seperti sebelumnya.
`gap_assist:=false` memilih manuver visual sebelumnya. Follower otomatis menunggu kamera dan IMU yang valid.
Tidak membaca layout world atau `/ground_truth/odom`. Parameter topic dan `use_sim_time` dapat diganti dari launch.
Kalibrasi fisik dan driver motor/sensor belum disediakan paket ini.
