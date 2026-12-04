# 🤖 ESP32 Robot Arm Controller

<div align="center">

**Desktop controller untuk robot arm 4-DOF berbasis ESP32, Python, dan servo motor**

Kontrol manual melalui keyboard · Forward Kinematics · Inverse Kinematics · Serial ACK · Mode simulasi

</div>

---

## ✨ Tentang proyek

Proyek ini menghubungkan aplikasi desktop Python dengan firmware ESP32 untuk mengendalikan robot arm 4-DOF. Aplikasi menyediakan slider, input sudut, kontrol keyboard, perhitungan posisi ujung gripper, serta inverse kinematics untuk mengubah target koordinat `X, Y, Z` menjadi sudut servo.

Jika ESP32 belum tersambung, aplikasi tetap dapat dijalankan dalam **mode simulasi** sehingga visualisasi gerakan dan perhitungan kinematika tetap bisa diuji.

## 🧩 Fitur utama

- Kontrol 4 servo: base, main arm, forearm, dan gripper.
- Kontrol keyboard dengan gerakan halus dan batas sudut `0–180°`.
- Forward Kinematics untuk menghitung posisi ujung gripper.
- Inverse Kinematics dengan pilihan siku atas atau siku bawah.
- Visualisasi robot dari tampak samping dan tampak atas.
- Komunikasi serial pada `115200 baud`.
- Konfirmasi gerakan melalui pesan `ACK`.
- Deteksi status boot/reset ESP32, termasuk indikasi `BROWNOUT`.
- Firmware melakukan attach servo bertahap dan smoothing gerakan.
- Skrip pengujian serial tanpa perlu menjalankan UI.

## 🏗️ Arsitektur

```mermaid
flowchart LR
    A[Python Tkinter UI] -->|base,main,fore,grip| B[USB Serial 115200]
    B --> C[ESP32]
    C --> D[Servo Base]
    C --> E[Servo Main Arm]
    C --> F[Servo Forearm]
    C --> G[Servo Gripper]
    C -->|ACK / READY| B
```

## 📁 Struktur proyek

```text
.
├── robot_arm_control.py              # Aplikasi kontrol desktop
├── test_serial.py                    # Pengujian serial tanpa UI
├── esp32_robot_arm/
│   └── esp32_robot_arm.ino           # Firmware ESP32
└── README.md
```

## 🔌 Wiring ESP32

| Komponen | GPIO ESP32 | Keterangan |
|---|---:|---|
| Base servo | `GPIO 13` | Sinyal servo base |
| Main arm servo | `GPIO 25` | Sinyal servo lengan utama |
| Forearm servo | `GPIO 14` | Sinyal servo lengan bawah |
| Gripper servo | `GPIO 27` | Sinyal servo penjepit |

> **Penting:** Jangan memberi daya beberapa servo langsung dari pin `5V` atau regulator kecil ESP32. Gunakan catu daya 5–6 V yang cukup, satukan `GND` catu daya servo dengan `GND` ESP32, dan pastikan kabel sinyal terhubung dengan benar.

## 🛠️ Persiapan

### Hardware

- Board ESP32.
- 4 servo motor.
- Mekanisme robot arm 4-DOF.
- Catu daya eksternal untuk servo.
- Kabel USB untuk komunikasi dan upload firmware.

### Software

- Arduino IDE dengan board ESP32.
- Python 3.
- Library Arduino **ESP32Servo**.
- Library Python **pyserial**.

Instal dependensi Python:

```bash
python -m pip install pyserial
```

## 🚀 Menjalankan proyek

### 1. Upload firmware ke ESP32

1. Buka `esp32_robot_arm/esp32_robot_arm.ino` di Arduino IDE.
2. Pilih board ESP32 dan port yang sesuai.
3. Pastikan library `ESP32Servo` sudah terpasang.
4. Upload firmware.
5. Buka Serial Monitor pada `115200 baud` untuk melihat pesan `READY`.

Saat boot normal, ESP32 akan mengirim contoh pesan:

```text
READY,POWERON
```

### 2. Jalankan aplikasi Python

```bash
python robot_arm_control.py
```

Pilih port ESP32, klik **Refresh**, lalu **Connect**. Jika tidak ada koneksi serial, aplikasi otomatis berjalan dalam mode simulasi.

### 3. Uji koneksi tanpa UI (opsional)

```bash
python test_serial.py
```

Skrip ini menunggu pesan `READY`, mengirim gerakan uji ke servo yang dipilih, dan menghitung jumlah `ACK` yang diterima.

## 🎮 Kontrol keyboard

| Tombol | Servo | Aksi saat tombol ditekan |
|---|---|---|
| `Q` / `A` | Base | Kiri / kanan |
| `W` / `S` | Main arm | Naik / turun |
| `E` / `D` | Forearm | Naik / turun |
| `R` / `F` | Gripper | Buka / tutup |

Klik area aplikasi terlebih dahulu agar fokus keyboard aktif. Saat mengetik di kolom input, tombol kontrol tidak akan menggerakkan robot.

## 📐 Kinematika

### Forward Kinematics

Masukkan sudut servo melalui slider atau kolom input. Aplikasi akan menghitung posisi ujung gripper dalam satuan centimeter:

```text
+X = depan
+Y = kiri setelah rotasi base
+Z = tinggi
```

### Inverse Kinematics

Masukkan target posisi `X`, `Y`, dan `Z`, kemudian pilih mode **Siku Atas** atau **Siku Bawah**. Aplikasi akan menghitung sudut base, main arm, dan forearm.

| Parameter | Nilai awal | Arti |
|---|---:|---|
| `L1` | 6 cm | Tinggi base |
| `L2` | 10 cm | Link main arm |
| `L3` | 10 cm | Link forearm |
| `L4` | 6 cm | Offset/gripper |

## 🔁 Protokol serial

Aplikasi mengirim empat sudut servo dalam satu baris:

```text
90,90,90,90\\n
```

ESP32 membalas target yang diterima:

```text
ACK,90,90,90,90
```

Pesan status saat boot:

```text
READY,POWERON
READY,BROWNOUT
READY,SOFTWARE
```

`BROWNOUT` biasanya menunjukkan tegangan turun karena catu daya servo tidak memadai atau ground belum tersambung bersama.

## 🧯 Troubleshooting

### ESP32 tidak muncul di daftar port

- Periksa kabel USB dan driver USB-to-serial.
- Tutup Serial Monitor atau aplikasi lain yang sedang memakai port.
- Klik **Refresh** pada aplikasi.

### Servo bergerak tidak stabil atau ESP32 reset

- Gunakan catu daya eksternal yang sesuai untuk servo.
- Hubungkan `GND` servo dan `GND` ESP32.
- Tambahkan kapasitor pada jalur suplai servo bila diperlukan.
- Kurangi beban mekanis robot arm.
- Perhatikan pesan `READY,BROWNOUT`.

### Servo tidak bergerak

- Pastikan nomor GPIO sesuai tabel wiring.
- Periksa kabel sinyal, VCC, dan GND.
- Jalankan `test_serial.py` untuk memisahkan masalah UI dari masalah hardware.
- Pastikan baud rate kedua sisi adalah `115200`.

### Target IK berada di luar jangkauan

Kurangi jarak target atau sesuaikan nilai `L1–L4`. Pastikan hasil sudut masih berada dalam rentang aman `0–180°`.

## ⚠️ Catatan keselamatan

- Lepaskan beban mekanis saat pengujian pertama.
- Jangan memegang lengan robot saat servo aktif.
- Uji setiap servo satu per satu dengan gerakan kecil.
- Gunakan batas sudut mekanis yang aman untuk konstruksi robot Anda.
- Jangan mengandalkan batas software saja jika mekanisme dapat menabrak rangka.

## 📄 Lisensi

Belum ditentukan. Tambahkan lisensi yang sesuai sebelum proyek dibagikan atau digunakan untuk distribusi publik.

---

<div align="center">

Dibuat untuk eksperimen robotika, embedded systems, dan kinematika 🤖

</div>

