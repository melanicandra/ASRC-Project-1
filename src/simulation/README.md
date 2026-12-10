# simulation

Paket khusus autonomous lapangan A dan B di Gazebo/RViz. Source terpisah dari paket strategy untuk pengembangan robot asli.

```bash
ros2 launch simulation a.launch.py
ros2 launch simulation b.launch.py
```

Jalankan salah satu; hentikan launch sebelumnya dengan Ctrl+C sebelum beralih lapangan.

- `launch/a.launch.py`, `b.launch.py`: memilih lapangan A/B dan memanggil launch bersama.
- `launch/simulation.launch.py`: seluruh pengaturan Gazebo, spawn robot, controller/bridge, deteksi kamera, autonomous dan RViz.
- `scripts/vision`: deteksi bola/box, preview serta JPG berurutan biru lalu hijau.
- `scripts/simulation`: seluruh logika gerbang dari kamera/IMU, perhitungan fitur gambar, bantuan lokal foto/celah dan docking. Executable dan node ROS bernama simulation.
- `scripts/controller`: relay perintah gerak ke Gazebo beserta pembatas/timeout.
- `scripts/visualize`: penyelarasan robot, jejak/objek lapangan di RViz, dan jendela preview kamera OpenCV.
- `src/capture_notification.cpp`, `rviz_plugins.xml`: notifikasi foto RViz.
- `config`: parameter autonomous, bridge, layout, GUI A/B dan konfigurasi RViz bersama.
- `urdf`, `meshes`, `worlds`: model robot dan world A/B yang digunakan.
- `captures`: hasil JPG autonomous, tanpa subfolder sesi.

Kecepatan utama 0,10 m/s; `speed`, `gui`, `rviz`, `camera_window`, dan `gap_assist` dapat diatur dari launch. Source program kamera dan kontrol tidak bergantung pada strategy. File pembuat lapangan dan kontrol manual sudah dihapus; world A/B yang digunakan tetap tersedia.

Jendela kamera OpenCV otomatis muncul pada launch A/B dan menampilkan preview berlabel 640×360 yang sama dengan RViz. Jendela tetap bisa dipakai dengan `rviz:=false`. Q/Esc atau tombol tutup hanya menutup preview. Gunakan `camera_window:=false` untuk menonaktifkannya.
