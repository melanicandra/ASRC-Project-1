# ASRC Project 1 – Autonomous Mobile Robot

## 1. Project Overview

Project ini dikembangkan untuk memenuhi tugas mata kuliah Arsitektur dan Sistem Robot Cerdas. Sistem yang digunakan merupakan robot autonomous berbasis ROS 2 yang disimulasikan menggunakan Gazebo Harmonic.

Robot dirancang untuk melakukan navigasi secara mandiri dengan memanfaatkan data kamera, IMU, dan odometri untuk mendukung pengambilan keputusan selama menyelesaikan misi.

## 2. Objectives

- Memahami arsitektur sistem robot berbasis ROS 2.
- Mengintegrasikan sensor, sistem persepsi, navigasi, dan kontrol robot.
- Menjalankan simulasi robot autonomous menggunakan Gazebo.
- Memvisualisasikan data robot menggunakan RViz2.
- Memahami komunikasi antar-node melalui ROS 2 topics.

## 3. Software Requirements

| Software | Version |
|---|---|
| Ubuntu | 24.04 LTS |
| ROS 2 | Jazzy Jalisco |
| Gazebo | Harmonic |
| RViz | RViz2 |
| Programming Language | Python and C++ |
| Computer Vision | OpenCV |
| Build System | Colcon |

## 4. System Architecture

Sistem robot terdiri dari beberapa subsistem:

- Simulation: Menyediakan lingkungan simulasi dan model robot.
- Perception: Mengolah data kamera untuk mendeteksi objek.
- Navigation: Menentukan pergerakan robot.
- Controller: Mengendalikan pergerakan robot berdasarkan perintah navigasi.
- Visualization: Menampilkan kondisi robot dan data sensor.

## 5. Project Structure

| Directory | Description |
|---|---|
| src/simulation | Package simulasi robot |
| src/strategy | Package strategi dan algoritma robot |
| docs/images | Dokumentasi hasil simulasi |

## 6. Installation

Pastikan Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic, dan Colcon sudah terinstal.

Masuk ke direktori workspace, aktifkan environment ROS 2, instal dependensi menggunakan rosdep, kemudian lakukan build menggunakan colcon.

## 7. Running the Simulation

Simulasi menyediakan dua lintasan pengujian, yaitu Track A dan Track B.

**Track A**

ros2 launch simulation a.launch.py

**Track B**

ros2 launch simulation b.launch.py

Kedua simulasi dijalankan secara bergantian untuk menghindari konflik komunikasi ROS 2.

## 8. ROS 2 Communication

| Topic | Function |
|---|---|
| /camera/image_raw | Camera image data |
| /camera/camera_info | Camera information |
| /imu/data | IMU sensor data |
| /odom | Robot odometry |
| /autonomous/cmd_vel | Autonomous velocity command |

## 9. Simulation Results

### Gazebo Simulation
![Gazebo Simulation](docs/images/simulation.png)

### RViz2 Visualization
![RViz2](docs/images/rviz.png)

### Camera Detection
![Camera Detection](docs/images/camera.png)

### ROS 2 Architecture
![ROS Graph](docs/images/ros_graph.png)

Tambahkan screenshot robot saat menjalankan simulasi.

### RViz2 Visualization

Tambahkan screenshot visualisasi robot dan sensor.

### Performance Evaluation

Catat hasil pengujian navigasi, deteksi objek, dan penyelesaian misi berdasarkan simulasi yang telah dilakukan.

## 10. Conclusion

Project ini digunakan sebagai sarana pembelajaran integrasi sistem robot cerdas dengan menghubungkan simulasi, sensor, persepsi, navigasi, dan kontrol melalui ROS 2. Keberhasilan sistem dievaluasi berdasarkan hasil pengujian simulasi.

## 11. Author

- Name: [Melani Candra S]
- Student ID: [4222401034]
- Study Program: Robotic Engineering Tecnology Program
- Institution: Politeknik Negeri Batam
- Course: Arsitektur dan Sistem Robot Cerdas
- Year: 2026
