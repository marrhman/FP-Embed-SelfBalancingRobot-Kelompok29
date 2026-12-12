# Self-Balancing Robot
<p align="center">
  <img src="<img width="5712" height="4284" alt="image" src="https://github.com/user-attachments/assets/4247e245-6acf-462d-9be3-63f15792d124" />
" alt="Header Self-Balancing Robot" width="100%">
</p>

# Self-Balancing Robot

**Final Project Praktikum Sistem Tertanam 2026/2027**

Dokumentasi perancangan, perakitan mekanik 3D print, penyolderan PCB bolong, pemrograman lengkap (ESP32-S3), kalibrasi, dan pengujian robot *self-balancing*.

## 1. Identitas Kelompok

| Informasi | Keterangan |
| ----- | ----- |
| **Nama Proyek** | Self-Balancing Robot |
| **Mata Kuliah** | Praktikum Sistem Tertanam |
| **Tahun Akademik** | 2026/2027 |
| **Nomor Kelompok** | 29 |
| **Institusi** | Institut Teknologi Sepuluh Nopember |
| **Program Studi** | Teknik Komputer |

### Anggota Kelompok

| No. | Nama | NRP |
| ----- | ----- | ----- |
| 1 | Umar Abdurrahman | 5024241010 |
| 2 | Lucky Adhi Suardhana | 5024241095 |
| 3 | La Rangga Abidzar Al Ghifari | 5024241064 |

## 2. Latar Belakang

*Self-Balancing Robot* merupakan robot beroda dua yang mempertahankan posisi tegaknya secara otomatis menggunakan sistem kendali umpan balik (*closed-loop control*).

Robot ini memiliki karakteristik seperti *inverted pendulum*, yaitu sistem yang secara alami tidak stabil ketika berada dalam posisi tegak. Ketika badan robot mengalami kemiringan, motor harus menggerakkan roda untuk mengoreksi posisi tersebut sebelum robot terjatuh.

Permasalahan tersebut diselesaikan menggunakan kombinasi sensor *Inertial Measurement Unit* (IMU), pemrosesan data sensor, dan algoritma kendali PID. Pada proyek ini, **ESP32-S3 DevKit** yang terpasang pada **PCB bolong (*perfboard* 5×7 cm)** digunakan sebagai pengendali utama untuk membaca sensor **MPU6050**, menghitung estimasi sudut menggunakan *Complementary Filter*, menjalankan PID, serta mengendalikan dua motor DC gearbox 6V melalui motor driver **L298N**. Robot juga dilengkapi **saklar daya rocker merah 2 kaki** untuk keamanan serta antarmuka kendali jarak jauh berbasis Wi-Fi Access Point sehingga pengguna dapat mengendalikan robot (maju, mundur, belok) sekaligus melakukan *live tuning* PID melalui *browser* pada *smartphone*.

### 2.1 Tujuan

1. Merancang robot beroda dua yang dapat mempertahankan keseimbangan secara mandiri tanpa penyangga eksternal.
2. Mengimplementasikan pembacaan orientasi menggunakan sensor MPU6050 melalui bus I2C (`SDA = GPIO 21`, `SCL = GPIO 20`).
3. Menerapkan *Complementary Filter* untuk memperoleh estimasi sudut kemiringan (*pitch*) yang stabil dan bebas *drift*.
4. Mengimplementasikan pengendali PID dengan kompensasi *deadzone* motor untuk menjaga keseimbangan robot.
5. Mengintegrasikan kendali jarak jauh dan *live tuning* PID menggunakan Wi-Fi Access Point pada ESP32-S3.
6. Menguji kemampuan robot dalam melewati lintasan lurus dan berkelok.

### 2.2 Target Pengujian

| Target | Kriteria | Nilai |
| ----- | ----- | ----- |
| **Keseimbangan** | Robot dapat berdiri di titik *start* tanpa penyangga eksternal | 80 |
| **Gerakan maju** | Robot dapat bergerak menuju Checkpoint 1 | 85 |
| **Manuver** | Robot dapat melewati kelokan menuju Checkpoint 2 | 90 |
| **Penyelesaian lintasan** | Robot mencapai Checkpoint 3 | 100 |

## 3. Spesifikasi Sistem

### 3.1 Spesifikasi Fisik

| Parameter | Spesifikasi |
| ----- | ----- |
| **Jenis robot** | Self-Balancing Robot |
| **Sistem roda** | *Differential drive* |
| **Jumlah roda** | 2 buah (Ø65 mm) |
| **Jumlah motor** | 2× DC Gearbox Motor TT 6V (rasio 1:48) |
| **Pengendali utama** | ESP32-S3 DevKit *(terpasang pada PCB Bolong via Female Header)* |
| **Sensor orientasi** | MPU6050 / GY-521 (6-axis IMU, I2C `0x68`) |
| **Motor driver** | L298N Dual H-Bridge |
| **Regulator daya** | Buck Converter Step-Down 5V (LM2596) |
| **Saklar daya** | Saklar Rocker Merah 2 Kaki *(seri pada jalur +7.4V)* |
| **Sistem komunikasi** | Wi-Fi Access Point ESP32 (`SelfBalanceBot_AP`) |
| **Antarmuka remote** | Web browser *Smartphone* (`http://192.168.4.1`) |
| **Sumber daya** | Baterai 2× Li-Ion 18650 (~7.4V nominal / 8.4V penuh) |
| **Material sasis** | 3D Print PLA (3 Pelat Datar `112×78×3 mm` + 2 Bracket Motor v4) + Spacer Kuningan M3 Male–Female 40 mm |
| **Lebar aktual / batas** | **17.0 cm** ($\le 20\text{ cm}$ ✅) |
| **Tinggi aktual / batas** | **15.3 cm** ($\le 30\text{ cm}$ ✅) |

### 3.2 Arsitektur Sistem

Sistem dibagi menjadi lima bagian utama:

1. **Sensor:** MPU6050 membaca percepatan linier dan kecepatan sudut (*pitch rate*) robot.
2. **Data processing:** ESP32-S3 menyaring data sensor menggunakan DLPF 44 Hz dan *Complementary Filter* ($\alpha = 0.98$, 200 Hz).
3. **Controller:** PID menghasilkan sinyal kendali berdasarkan selisih sudut aktual dan *setpoint*, ditambah kompensasi *deadzone* motor.
4. **Actuator:** Motor driver L298N mengatur arah dan kecepatan PWM kedua motor DC gearbox 6V (`GPIO 4–9`).
5. **Remote:** WebServer pada ESP32-S3 menerima perintah manuver dan pembaruan parameter PID secara *real-time* dari *smartphone*.

#### Block Diagram

```mermaid
flowchart TD
    A["Smartphone Browser (192.168.4.1)"] -->|"Wi-Fi AP Commands & Live PID"| B["ESP32-S3 WebServer"]
    C["MPU6050 (I2C 0x68, GPIO 21/20)"] -->|"Accel + Gyro (200 Hz)"| D["Complementary Filter"]
    D --> E["Estimated Pitch Angle"]
    B --> F["Target Pitch & Steering Offset"]
    E --> G["PID Controller + Deadzone Comp."]
    F --> G
    G --> H["PWM Left & Right (GPIO 4-9)"]
    H --> I["Motor Driver L298N"]
    I --> J["Left DC Motor 6V"]
    I --> K["Right DC Motor 6V"]
    J --> L["Robot Movement"]
    K --> L
    L --> C
```

#### Alur Kerja Sistem

1. Saat saklar merah di-ON-kan, ESP32-S3 melakukan kalibrasi bias *gyroscope* otomatis selama 2 detik.
2. MPU6050 dibaca setiap `5 ms` (`200 Hz`) melalui I2C 400 kHz (`SDA = GPIO 21`, `SCL = GPIO 20`).
3. *Complementary Filter* menggabungkan *gyroscope* dan *accelerometer* menjadi estimasi sudut stabil.
4. PID membandingkan sudut aktual dengan *setpoint* (termasuk pergeseran *setpoint* dari perintah maju/mundur remote).
5. Output PID dikompensasi terhadap *deadzone* motor L298N lalu diubah menjadi sinyal PWM + arah untuk motor kiri dan kanan.
6. Jika sudut kemiringan melebihi $\pm 45^\circ$, sistem *safety cutoff* otomatis mematikan motor dan aktif kembali saat robot ditegakkan ($|\theta| < 12^\circ$).

## 4. Hardware dan Bill of Materials (BOM)

### 4.1 Daftar Komponen Lengkap (Final)

*Seluruh komponen menggunakan inventaris pribadi kelompok dan pembelian mandiri.*

| No. | Komponen | Jumlah | Status Pengadaan | Keterangan |
| ----- | ----- | ----- | ----- | ----- |
| 1 | **ESP32-S3 DevKit** | 1 pcs | **Sudah Punya** | Mikrokontroler utama + Wi-Fi AP bawaan *(Lantai 2)* |
| 2 | **Motor DC Gearbox TT 6V (1:48)** | 2 pcs | **Sudah Punya** | Penggerak roda kiri dan kanan *(Bawah Lantai 1)* |
| 3 | **Motor Driver L298N** | 1 pcs | **Sudah Punya** | Dual H-Bridge motor driver *(Lantai 1 kiri)* |
| 4 | **Roda Motor Gearbox (Ø65 mm)** | 2 pcs | **Sudah Punya** | *Press-fit* pada *shaft* motor DC gearbox |
| 5 | **PCB Bolong (*Perfboard* 5×7 cm)** | 1 pcs | **Beli Mandiri** | Pengganti breadboard agar rangkaian permanen & tahan getaran *(Lantai 2)* |
| 6 | **Pin Header Female & Male (1×40 pin)** | 1 strip + 1 strip | **Beli Mandiri** | Soket *plug-and-play* ESP32-S3 & konektor kabel di PCB bolong |
| 7 | **Saklar Rocker Merah 2 Kaki** | 1 pcs | **Beli Mandiri** | Pemutus daya utama (dipasang seri pada jalur `+7.4V`) |
| 8 | **IMU MPU6050 Sensor (GY-521)** | 1 pcs | **Beli Mandiri** | Sensor IMU 6-axis I2C *(Lantai 1 sumbu poros roda)* |
| 9 | **Buck Converter 5V (LM2596)** | 1 pcs | **Beli Mandiri** | Regulator tegangan 7.4V → **5.00V** *(Lantai 1 kanan)* |
| 10 | **Baterai Li-Ion 18650 (2×) + Holder** | 2 pcs + 1 holder | **Beli Mandiri** | Sumber daya ~7.4V nominal / 8.4V penuh *(Lantai 3 atas)* |
| 11 | **Kabel Jumper M–F (20), M–M (10), F–F (4)** | 1 set | **Beli Mandiri** | Koneksi PCB bolong ke MPU6050, L298N, dan distribusi daya |
| 12 | **Kapasitor Elektrolit (Elko) 470–1000 µF (16V/25V)** | 1 pcs | **Beli Mandiri** | Dijepit langsung di terminal skrup `+12V` & `GND` L298N *(Lantai 1)* |
| 13 | **Kapasitor Keramik 100 nF (kode `104`)** | 2 pcs | **Beli Mandiri** | Disolder melintang pada 2 kaki tembaga Motor DC Kiri & Kanan *(Bawah Lantai 1)* |
| 14 | **Sasis 3D Print PLA (Model A · Opsi A)** | 1 set (5 part) | **Cetak Mandiri (~85 g PLA)** | 3 pelat datar `112×78×3 mm` + 2 bracket motor v4 (`22×28×34.5 mm`) |
| 15 | **Spacer Kuningan M3 Male–Female (40 mm)** | 8–10 pcs *(pakai 8)* | **Beli Mandiri** | 4 pcs Lantai 1→2 + 4 pcs Lantai 2→3 *(sejajar lurus vertikal, drat Male 6 mm)* |
| 16 | **Baut M3 × 6 mm** | 20 pcs *(pakai 10)* | **Beli Mandiri** | 4× kunci spacer Lantai 1 dari bawah + 4× L298N + 2× holder baterai |
| 17 | **Baut M3 × 10 / 12 mm** | 4–6 pcs *(pakai 4)* | **Beli Mandiri** | Mengikat 2× flensa Bracket Motor v4 ke Pelat 1 |
| 18 | **Baut M3 × 25 mm** | 6 pcs *(pakai 4)* | **Beli Mandiri** | Mengikat badan kedua Motor DC TT secara vertikal (`17.5 mm`) ke Bracket v4 |
| 19 | **Mur M3** | 12–15 pcs *(pakai 12)* | **Beli Mandiri** | 4× kunci puncak spacer Lantai 3 + 4× baut motor + 4× baut bracket |
| 20 | **Double Tape Foam** | 1 roll | **Beli Mandiri** | Peredam getaran MPU6050 & perekat Buck 5V / PCB bolong |

### 4.2 Spesifikasi Komponen Aktual

| Komponen | Merek / Model | Spesifikasi Aktual |
| ----- | ----- | ----- |
| **ESP32** | ESP32-S3 DevKit | Dual-core LX7 240 MHz, Wi-Fi 802.11 b/g/n |
| **IMU** | MPU6050 (GY-521) | I2C (Alamat `0x68`), 6-axis Gyro + Accel, DLPF 44 Hz |
| **Motor kiri & kanan** | DC Gearbox Motor TT Kuning | 3V–6V (rasio 1:48, suplai dari Buck `OUT+` melalui L298N) |
| **Motor driver** | L298N | Dual H-Bridge DC Motor Driver *(drop ~1.5V–1.8V)* |
| **Baterai** | 2× Li-Ion 18650 (Seri) | Nominal 7.4V (penuh 8.4V) |
| **Buck Converter** | LM2596 Step-Down | Output dikalibrasi tepat **5.00V** untuk ESP32-S3 & L298N |
| **Roda** | Roda Motor TT | Diameter 65 mm, lebar 26 mm |

### 4.3 Rincian Biaya Riil

| No. | Komponen | Jumlah | Harga Satuan | Subtotal |
| ----- | ----- | ----- | ----- | ----- |
| 1 | ESP32-S3 DevKit, Motor DC TT (2), L298N, Roda (2) | 1 paket | Rp 0 *(Sudah Punya)* | Rp 0 |
| 2 | IMU MPU6050 Sensor | 1 | Rp [50.298 ] | Rp [50.298 ] |
| 3 | Buck Converter 5V (LM2596) | 1 | Rp [17.000  ] | Rp [ ] |
| 4 | Baterai 18650 (2×) + Holder | 2 pcs | Rp [10.000] | Rp [20.000 ] |
| 5 | PCB Bolong 7×9 cm + Pin Header Female & Male | 1 set | Rp [12.000 ] | Rp [12.000 ] |
| 6 | Saklar Rocker Merah 2 Kaki | 1 | Rp [500 ] | Rp [500 ] |
| 7 | Jumper M–F, M–M, F–F + Elko 470–1000 µF + Keramik 100 nF (2) | 1 set | Rp [25.000 ] | Rp [25.000 ] |
| 8 | Spacer Kuningan M3 Male–Female 40 mm (10) + Baut M3×6/10/25 + Mur M3 | 1 set | Rp [15.000 ] | Rp [15.000 ] |
| 9 | Cetak 3D Print PLA (~85 g) & Double Tape Foam | 1 set | Rp [free ] | Rp [free ] |
| | **Total Biaya Pengeluaran Kelompok** | | | **Rp [139.798 ]** |

## 5. Perakitan Mekanik

### 5.1 Desain Sasis 3D Print (Model A · Opsi A)

Sasis menggunakan **3 pelat datar identik berukuran `112 × 78 × 3.0 mm`** yang dihubungkan secara sejajar lurus vertikal oleh **8× Spacer Kuningan M3 Male–Female `40 mm`** (4 tiang Lantai 1→2 + 4 tiang Lantai 2→3):

- **Lantai 1 (`01_base_plate.stl`):** Ruang vertikal 40 mm sangat lega untuk heatsink L298N (27 mm), pulau tengah MPU6050, dan Buck Converter 5V. Kedua **Bracket Motor v4** (`04_tt_motor_bracket_v4_EXACT_TT_x2.stl`) berbentuk T-flange menggeser badan motor TT masuk rapi ke bawah Pelat 1 sehingga total lebar robot tetap **`17.0 cm`** ($\le 20\text{ cm}$), dengan lubang baut motor vertikal tepat `17.5 mm` di belakang bodi dan poros putih bebas di depan bracket.
- **Lantai 2 (`02_mid_plate_esp32.stl`):** Dilengkapi rel penahan untuk **PCB Bolong `5×7 cm`** (bersama soket ESP32-S3), lubang ventilasi tengah, dan slot kabel belakang sejajar. Drat Male 6 mm dari Spacer Lantai 1 menembus pelat 3 mm dan langsung dikunci ujung Female Spacer Lantai 2 tanpa baut tambahan.
- **Lantai 3 (`03_top_battery_plate.stl`):** Dilengkapi dinding penahan (*cradle*) untuk holder 2×18650, slot tali velcro, dan dikunci dari atas memakai 4× Mur M3. Menempatkan baterai di tingkat atas menaikkan *Center of Mass* (CoM) sehingga robot lebih stabil saat diseimbangkan oleh PID.

### 5.2 Penempatan Komponen per Lantai

| Komponen | Lantai / Posisi | Metode Pemasangan |
| ----- | ----- | ----- |
| **Bracket Motor v4 (2×)** | Bawah Pelat 1 (kiri & kanan) | 4× Baut M3 × 10/12 mm + 4× Mur M3 |
| **Motor DC Gearbox TT 6V (2×)** | Dinding rata luar Bracket v4 | 4× Baut M3 × 25 mm + 4× Mur M3 *(vertikal 17.5 mm)* |
| **Kapasitor Keramik 100 nF (2×)** | Bawah Lantai 1 *(di badan Motor Kiri & Kanan)* | Disolder melintang langsung di 2 kaki tembaga belakang motor |
| **Roda Ø65 mm (2×)** | Poros putih luar motor kiri & kanan | *Press-fit* pada *shaft* motor |
| **Motor Driver L298N** | Lantai 1 sisi kiri | 4× Baut M3 × 6 mm |
| **Kapasitor Elko 470–1000 µF (1×)** | Lantai 1 *(di terminal skrup biru L298N)* | Dijepit bareng kabel daya: kaki `+` ke `+12V`, garis putih `–` ke `GND` |
| **Sensor IMU MPU6050** | Lantai 1 pulau tengah *(sumbu poros roda)* | *Double tape foam* tebal *(peredam getaran)* |
| **Buck Converter 5V (LM2596)** | Lantai 1 sisi kanan | *Double tape foam* |
| **PCB Bolong + ESP32-S3 DevKit** | Lantai 2 tengah *(di dalam rel)* | ESP32-S3 pada *Female Header* PCB bolong + *double tape* |
| **Saklar Rocker Merah 2 Kaki** | Tepi belakang/samping Lantai 2/3 | Lem tembak / *double tape* *(mudah dijangkau jari)* |
| **Baterai 2× 18650 + Holder** | Lantai 3 atas *(di dalam cradle)* | 2× Baut M3 × 6 mm + *double tape foam* / velcro |

### 5.3 Posisi Sensor IMU

MPU6050 dipasang rata pada pulau tengah **Lantai 1** tepat di sumbu poros roda (`Y = 0`) dengan ketentuan:

- Dekat poros roda agar gangguan percepatan ayunan (*swing acceleration*) minimal saat robot miring.
- Menggunakan *double tape foam* tebal untuk meredam getaran frekuensi tinggi dari motor DC gearbox (ditambah kapasitor keramik 100 nF pada kedua motor).
- Terpasang sejajar lurus tepi pelat (tidak serong/diagonal) agar sumbu kemiringan (*pitch*) sesuai dengan pembacaan *firmware*.

## 6. Wiring dan Distribusi Daya

### 6.1 Konfigurasi Pin ESP32-S3 (L298N + MPU6050 di PCB Bolong)

| Modul | Pin Modul | Pin Tujuan / ESP32-S3 | Keterangan |
| ----- | ----- | ----- | ----- |
| **Baterai 7.4V** | Kabel Merah (`+`) | **Saklar Merah · Kaki 1** | Dipasang seri hanya pada jalur positif |
| **Saklar Merah** | **Kaki 2 (`OUT`)** | **Buck Converter `IN+`** | Masuk input Buck Converter LM2596 |
| **Buck Converter** | `OUT+` *(set tepat `5.00V`)* | **ESP32-S3 `5V / VIN`** & **L298N `+12V`** | Dicabang paralel dari `OUT+` Buck *(pasang Elko 470–1000 µF di terminal `+12V` & `GND` L298N!)* |
| **Semua Modul** | Semua pin `GND` | **Rel Timah `Common GND` PCB Bolong** | Baterai, Buck, L298N, ESP32-S3, MPU6050 wajib 1 GND |
| **MPU6050** | `VCC` / `GND` | `3V3` / `GND` | Header 4-pin di PCB bolong |
| **MPU6050** | `SDA` / `SCL` | `GPIO 21` / `GPIO 20` | Bus I2C ESP32-S3 (Alamat `0x68`) |
| **L298N (Kiri)** | `ENA` / `IN1` / `IN2` | `GPIO 4` / `GPIO 5` / `GPIO 6` | **Lepas jumper `ENA`!** |
| **L298N (Kanan)** | `IN3` / `IN4` / `ENB` | `GPIO 7` / `GPIO 8` / `GPIO 9` | **Lepas jumper `ENB`!** |
| **L298N Logika** | `+5V` / Jumper `5V_EN` | **Dibiarkan kosong** / **Tetap terpasang** | Jangan disambung ke 5V Buck/ESP32-S3 |
| **L298N Output** | `OUT1–2` / `OUT3–4` | Motor Kiri / Motor Kanan | Masing-masing disolder paralel **Kapasitor Keramik `100 nF`** melintang di 2 kaki motor |

### 6.2 Diagram Distribusi Daya

```mermaid
flowchart TD
    A["Baterai 2x 18650 (~7.4V)"] --> SW["Saklar Rocker Merah 2 Kaki (Seri di +7.4V)"]
    SW --> F["Buck Converter LM2596 (IN+ -> OUT+ 5.00V)"]
    F --> B["Percabangan Paralel (5.00V)"]

    B --> C["L298N +12V (+ Elko 470-1000uF di skrup +12V & GND)"]
    C --> D["Motor Kiri 6V (+ Keramik 100nF melintang 2 kaki)"]
    C --> E["Motor Kanan 6V (+ Keramik 100nF melintang 2 kaki)"]

    B --> G["PCB Bolong (Lantai 2) -> ESP32-S3 5V / VIN"]
    G --> H["ESP32-S3 3.3V"]
    H --> I["MPU6050 VCC"]

    A --> K["Rel Timah Common GND (PCB Bolong)"]
    K --> C
    K --> F
    K --> G
    K --> I
```

#### Catatan Keselamatan, Penempatan Kapasitor & ESP32-S3

![Pemasangan Kapasitor Elko dan Keramik 100nF](assets/real_pasang_kapasitor.jpg)

1. **Penempatan Kapasitor Elko 470–1000 µF (Lantai 1, berpolaritas):** Tidak dipasang di PCB Bolong Lantai 2, melainkan **dijepit langsung pada terminal skrup biru L298N** — **kaki panjang (`+`)** ke `+12V` (bareng kabel Buck `OUT+`) dan **kaki pendek sisi garis putih (`–`)** ke `GND` L298N. Tekuk badan kapasitornya sedikit ke samping agar tidak mentok Pelat 2.
2. **Penempatan 2× Kapasitor Keramik 100 nF (Bawah Lantai 1, tanpa polaritas):** Solder **melintang langsung di antara 2 kaki tembaga** belakang badan Motor DC Kiri & Kanan (atau jepit langsung di skrup `OUT1–OUT2` & `OUT3–OUT4` L298N) untuk meredam *noise* EMI. *(Lihat variasi pemasangan pada `assets/real_alternatif_kapasitor.jpg`.)*
3. **Kalibrasi Buck Converter LM2596** ke tepat **`5.00V`** (jangan lebih dari `5.2V` karena `OUT+` langsung masuk ke pin `5V` ESP32-S3!).
4. **Catatan `GPIO 20` pada ESP32-S3:** Pada ESP32-S3, `GPIO 20` juga merupakan pin USB-OTG D+; gunakan port **USB-UART/COM** untuk *upload* kode, atau lepas sementara kabel `SCL` di `GPIO 20` saat proses *upload* jika menggunakan port USB-OTG native.

## 7. Software dan Persiapan Lingkungan

### 7.1 Software & Library yang Digunakan

*Tanpa library pihak ketiga — 100% memakai library bawaan ESP32 Arduino Core (kompatibel v2.x & v3.x).*

| Software / Library | Fungsi |
| ----- | ----- |
| **Arduino IDE** | Pemrograman dan *upload firmware* ESP32-S3 |
| **ESP32 Arduino Core 2.x / 3.x** | *Board support* dan PWM (`ledcAttach` / `ledcWrite`) |
| `Wire.h` | Komunikasi I2C 400 kHz dengan MPU6050 (pembacaan register langsung) |
| `WiFi.h` | Membuat *Wi-Fi Access Point* ESP32 (`SelfBalanceBot_AP`) |
| `WebServer.h` | Menyediakan halaman *remote control* & *live PID tuning* di browser HP |
| `Preferences.h` | Menyimpan nilai `Kp, Ki, Kd, Setpoint Offset, Deadzone` permanen ke Flash NVS |

### 7.2 Persiapan Arduino IDE

1. Instal Arduino IDE dan paket board **ESP32 by Espressif Systems** melalui *Boards Manager*.
2. Pilih board **ESP32S3 Dev Module** dan port COM yang sesuai.
3. Atur *baud rate* Serial Monitor ke `115200`.

## 8. Implementasi Sistem Kendali

### 8.1 Akuisisi Data IMU

Sudut kemiringan (*pitch*) dari *accelerometer* dihitung menggunakan:

$$
\theta_{acc} = \operatorname{atan2}\left(a_x, \sqrt{a_y^2 + a_z^2}\right) \times \frac{180}{\pi}
$$

Kecepatan sudut dari *gyroscope* (sensitivitas $\pm 250^\circ/\text{s}$, DLPF 44 Hz) dihitung menggunakan:

$$
\omega = \frac{G_y}{131.0} - \text{bias}_y
$$

### 8.2 Complementary Filter

Menggabungkan respons cepat *gyroscope* dan referensi gravitasi *accelerometer*:

$$
\theta_t = \alpha (\theta_{t-1} + \omega_t \Delta t) + (1 - \alpha)\theta_{acc}
$$

dengan $\alpha = 0.98$ dan periode *loop* tetap $\Delta t = 5\text{ ms}$ (**200 Hz**).

### 8.3 PID Controller

Error sudut dihitung terhadap *setpoint*:

$$
e(t) = \theta(t) - \theta_{\text{target}}
$$

Sinyal kendali diskrit (dengan *anti-windup* pada suku integral):

$$
u(t) = K_p e(t) + K_i \sum e(t)\Delta t + K_d \omega_t
$$

| Parameter | Nilai Awal (*Default*, untuk mulai diuji) | Nilai Final Aktual |
| ----- | ----- | ----- |
| $K_p$ | `18.0` | [Isi setelah pengujian fisik] |
| $K_i$ | `0.0` *(naikkan setelah respons P dan D stabil)* | [Isi setelah pengujian fisik] |
| $K_d$ | `0.8` | [Isi setelah pengujian fisik] |
| **Setpoint Offset** | `0.0°` | [Nilai aktual]° |
| **Min PWM Deadzone** | `45` | [Nilai aktual] |
| **Frekuensi kontrol** | `200 Hz` (`5 ms`) | `200 Hz` |
| **Safety Fall Cutoff** | $\pm 45^\circ$ *(re-arm otomatis $< 12^\circ$)* | $\pm 45^\circ$ |

Nilai `Kp = 18`, `Ki = 0`, dan `Kd = 0.8` adalah **titik awal tuning, bukan nilai final yang sudah tervalidasi**. Mode Access Point hanya menyediakan koneksi dashboard dan tidak menentukan nilai PID. Sesuaikan nilai pada robot yang ditopang/diamankan: atur arah koreksi motor terlebih dahulu, naikkan `Kp` bertahap, tambahkan `Kd` untuk meredam osilasi, lalu naikkan `Ki` sedikit demi sedikit hanya bila masih ada bias steady-state.

### 8.4 Motor Control & Kompensasi Deadzone

$$
PWM_L = \text{deadzone}(u) + s, \quad PWM_R = \text{deadzone}(u) - s
$$

Karena motor DC TT 6V + L298N memiliki gesekan awal (*deadzone* sekitar PWM 35–55 dari 255), nilai `minPwmDeadzone` ditambahkan otomatis saat $|u| \ge 2$ agar koreksi kemiringan kecil tetap responsif.

### 8.5 Wi-Fi Remote Control & Live PID Tuning

| Parameter | Konfigurasi |
| ----- | ----- |
| **SSID** | `SelfBalanceBot_AP` |
| **Password** | `12345678` |
| **IP Address** | `http://192.168.4.1` |
| **Port** | `80` |
| **Interface** | Web browser *Smartphone* *(matikan Data Seluler saat konek)* |

- **Maju / Mundur:** Menggeser $\theta_{\text{target}}$ sebesar $\pm 3.2^\circ$ agar robot condong dan melaju stabil.
- **Kiri / Kanan:** Memberikan selisih PWM differential ($\pm 55$) antara roda kiri dan kanan.
- **Live PID Tuning:** Mengubah `Kp`, `Ki`, `Kd`, `Setpoint Offset`, dan `Min PWM Deadzone` langsung dari browser HP lalu klik **Simpan Permanen ke ESP32** tanpa upload ulang kabel USB.

## 9. Source Code Firmware Lengkap (ESP32-S3)

Kedua program di bawah ini siap langsung di-*copy-paste* ke Arduino IDE tanpa perlu menginstal *library* tambahan.

### 9.1 `01_test_hardware_awal.ino` — Uji Sensor MPU6050 & Arah Motor L298N

Jalankan program ini terlebih dahulu untuk memastikan alamat I2C MPU6050 (`0x68`), sumbu kemiringan (`X` atau `Y`), dan arah putar kedua motor sudah sesuai.

```cpp
/*
 * ============================================================================
 * 01_test_hardware_awal.ino — Tes Sensor MPU6050 & Arah Motor L298N
 * Jalankan kode ini DULU sebelum upload kode PID penuh!
 *
 * Pinout ESP32-S3:
 *   MPU6050 : SDA = GPIO 21, SCL = GPIO 20
 *   L298N L : ENA = GPIO 4,  IN1 = GPIO 5,  IN2 = GPIO 6
 *   L298N R : IN3 = GPIO 7,  IN4 = GPIO 8,  ENB = GPIO 9
 *
 * Buka Serial Monitor (115200 baud):
 *   - Ketik '1' -> Motor Kiri MAJU 1 detik
 *   - Ketik '2' -> Motor Kanan MAJU 1 detik
 *   - Ketik '3' -> Kedua Motor MAJU 1 detik
 *   - Ketik '4' -> Kedua Motor MUNDUR 1 detik
 * ============================================================================
 */

#include <Wire.h>

// Pinout L298N (ESP32-S3: GPIO 4..9)
const int PIN_ENA = 4;
const int PIN_IN1 = 5;
const int PIN_IN2 = 6;
const int PIN_IN3 = 7;
const int PIN_IN4 = 8;
const int PIN_ENB = 9;

const uint8_t MPU_ADDR = 0x68;
const int PWM_FREQ = 1000;
const int PWM_RES  = 8; // 0..255

void setPwm(int pin, int val) {
  val = constrain(val, 0, 255);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(pin, val);
#else
  int ch = (pin == PIN_ENA) ? 0 : 1;
  ledcWrite(ch, val);
#endif
}

void driveMotors(int leftPwm, int rightPwm) {
  // Motor Kiri
  if (leftPwm > 0) {
    digitalWrite(PIN_IN1, HIGH);
    digitalWrite(PIN_IN2, LOW);
  } else if (leftPwm < 0) {
    digitalWrite(PIN_IN1, LOW);
    digitalWrite(PIN_IN2, HIGH);
  } else {
    digitalWrite(PIN_IN1, LOW);
    digitalWrite(PIN_IN2, LOW);
  }
  setPwm(PIN_ENA, abs(leftPwm));

  // Motor Kanan
  if (rightPwm > 0) {
    digitalWrite(PIN_IN3, HIGH);
    digitalWrite(PIN_IN4, LOW);
  } else if (rightPwm < 0) {
    digitalWrite(PIN_IN3, LOW);
    digitalWrite(PIN_IN4, HIGH);
  } else {
    digitalWrite(PIN_IN3, LOW);
    digitalWrite(PIN_IN4, LOW);
  }
  setPwm(PIN_ENB, abs(rightPwm));
}

void setup() {
  Serial.begin(115200);
  delay(400);
  Serial.println("\n=== TES HARDWARE AWAL SELF-BALANCING ROBOT ===");

  pinMode(PIN_IN1, OUTPUT);
  pinMode(PIN_IN2, OUTPUT);
  pinMode(PIN_IN3, OUTPUT);
  pinMode(PIN_IN4, OUTPUT);

#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(PIN_ENA, PWM_FREQ, PWM_RES);
  ledcAttach(PIN_ENB, PWM_FREQ, PWM_RES);
#else
  ledcSetup(0, PWM_FREQ, PWM_RES);
  ledcAttachPin(PIN_ENA, 0);
  ledcSetup(1, PWM_FREQ, PWM_RES);
  ledcAttachPin(PIN_ENB, 1);
#endif
  driveMotors(0, 0);

  // Inisialisasi I2C & MPU6050 (ESP32-S3: SDA = 21, SCL = 20)
  Wire.begin(21, 20);
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B); // PWR_MGMT_1
  Wire.write(0x00); // Wake up MPU6050
  uint8_t err = Wire.endTransmission();

  if (err == 0) {
    Serial.println("[OK] MPU6050 terdeteksi di alamat I2C 0x68!");
  } else {
    Serial.print("[ERROR] MPU6050 TIDAK terdeteksi! Cek SDA(21), SCL(20), 3V3, GND. Err=");
    Serial.println(err);
  }

  Serial.println("Perintah Serial Monitor: '1'=Kiri Maju, '2'=Kanan Maju, '3'=Keduanya Maju, '4'=Mundur");
}

void loop() {
  // Baca raw Accelerometer MPU6050 untuk cek sudut & sumbu
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B); // ACCEL_XOUT_H
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, (uint8_t)6, (uint8_t)true);

  if (Wire.available() == 6) {
    int16_t ax = (Wire.read() << 8) | Wire.read();
    int16_t ay = (Wire.read() << 8) | Wire.read();
    int16_t az = (Wire.read() << 8) | Wire.read();

    float pitchX = atan2((float)ax, sqrt((float)ay * ay + (float)az * az)) * 180.0f / PI;
    float pitchY = atan2((float)ay, sqrt((float)ax * ax + (float)az * az)) * 180.0f / PI;

    Serial.printf("Sudut X: %6.2f deg | Sudut Y: %6.2f deg  (cek sumbu mana yg berubah saat robot miring depan/belakang!)\n", pitchX, pitchY);
  }

  // Cek perintah tes motor dari Serial Monitor
  if (Serial.available()) {
    char c = Serial.read();
    if (c == '1') {
      Serial.println(">> TES MOTOR KIRI MAJU (PWM 160)...");
      driveMotors(160, 0); delay(1000); driveMotors(0, 0);
    } else if (c == '2') {
      Serial.println(">> TES MOTOR KANAN MAJU (PWM 160)...");
      driveMotors(0, 160); delay(1000); driveMotors(0, 0);
    } else if (c == '3') {
      Serial.println(">> TES KEDUA MOTOR MAJU (PWM 160)...");
      driveMotors(160, 160); delay(1000); driveMotors(0, 0);
    } else if (c == '4') {
      Serial.println(">> TES KEDUA MOTOR MUNDUR (PWM -160)...");
      driveMotors(-160, -160); delay(1000); driveMotors(0, 0);
    }
  }

  delay(200);
}
```

### 9.2 `02_self_balancing_robot.ino` — Firmware Utama (Complementary Filter + PID + Wi-Fi Remote)

Sesuaikan 4 konstanta orientasi di baris atas (`USE_PITCH_Y_AXIS`, `INVERT_ANGLE_SIGN`, `INVERT_LEFT_MOTOR`, `INVERT_RIGHT_MOTOR`) berdasarkan hasil pengujian kode pertama, lalu *upload* ke ESP32-S3.

```cpp
/*
 * ============================================================================
 * 02_self_balancing_robot.ino — Firmware Utama Self-Balancing Robot ESP32-S3
 * Fitur:
 *   1. Pembacaan MPU6050 (I2C 400kHz + DLPF 44Hz anti getaran motor)
 *   2. Kalibrasi bias Gyro otomatis 2 detik saat menyala
 *   3. Complementary Filter (alpha = 0.98, loop tetap 200 Hz / 5 ms)
 *   4. Kendali PID + Deadzone Compensation L298N + Safety Cutoff (> 45 deg)
 *   5. Wi-Fi Access Point ESP32 (SSID: SelfBalanceBot_AP, Pass: 12345678)
 *      Buka http://192.168.4.1 di browser HP untuk Remote Control + Live PID Tuning!
 *   6. Simpan parameter Kp/Ki/Kd & Setpoint ke Flash ESP32 (tidak hilang saat OFF)
 *
 * Pinout ESP32-S3:
 *   MPU6050 : SDA = GPIO 21, SCL = GPIO 20 (VCC -> 3V3, GND -> GND)
 *   L298N L : ENA = GPIO 4,  IN1 = GPIO 5,  IN2 = GPIO 6 (Lepas jumper ENA!)
 *   L298N R : IN3 = GPIO 7,  IN4 = GPIO 8,  ENB = GPIO 9 (Lepas jumper ENB!)
 * ============================================================================
 */

#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>

// ======================= PENGATURAN ORIENTASI & ARAH =======================
// Ubah true/false di bawah ini sesuai hasil 01_test_hardware_awal.ino!
const bool USE_PITCH_Y_AXIS   = false; // false = pakai sumbu X, true = jika MPU6050 dipasang miring 90 deg (sumbu Y)
const bool INVERT_ANGLE_SIGN  = false; // true = jika miring ke depan terbaca minus (-)
const bool INVERT_LEFT_MOTOR  = false; // true = jika roda kiri berputar terbalik
const bool INVERT_RIGHT_MOTOR = false; // true = jika roda kanan berputar terbalik

// ======================= KONFIGURASI WI-FI AP ==============================
const char* AP_SSID = "SelfBalanceBot_AP";
const char* AP_PASS = "12345678";

// ======================= PINOUT HARDWARE (ESP32-S3) ========================
const int PIN_SDA = 21;
const int PIN_SCL = 20;
const int PIN_ENA = 4;
const int PIN_IN1 = 5;
const int PIN_IN2 = 6;
const int PIN_IN3 = 7;
const int PIN_IN4 = 8;
const int PIN_ENB = 9;

const uint8_t MPU_ADDR = 0x68;
const int PWM_FREQ = 1000;
const int PWM_RES  = 8; // 0..255

// ======================= PARAMETER KENDALI (BISA DIUBAH DARI HP) ===========
float Kp             = 18.0f;  // Nilai awal konservatif; sesuaikan lewat uji fisik
float Ki             = 0.0f;   // Tambahkan setelah Kp dan Kd stabil
float Kd             = 0.8f;   // Nilai awal untuk meredam osilasi
float alphaFilter    = 0.98f;  // Complementary Filter alpha (0.96..0.99)
float setpointOffset = 0.0f;   // Koreksi titik seimbang alami robot (derajat)
int   minPwmDeadzone = 45;     // Kompensasi gesekan awal motor TT + L298N (35..65)
float maxFallAngle   = 45.0f;  // Cutoff aman jika robot terjatuh

// ======================= VARIABEL STATE ====================================
float gyroBias = 0.0f;
float estAngle = 0.0f;
float estGyroRate = 0.0f;
float pidIntegral = 0.0f;
int   lastPwmL = 0;
int   lastPwmR = 0;
bool  isFallen = false;

// Perintah Remote Control HP
float remotePitchCmd = 0.0f;   // + maju (miring depan), - mundur (miring belakang)
int   remoteTurnCmd  = 0;      // + belok kiri, - belok kanan
float moveTiltDeg    = 3.2f;   // Sudut miring saat tombol Maju/Mundur ditekan
int   turnPwmAmt     = 55;     // Beda PWM saat berbelok

const unsigned long LOOP_US = 5000; // 5 ms = 200 Hz
unsigned long lastLoopUs = 0;

WebServer server(80);
Preferences prefs;

// ======================= FUNGSI MPU6050 ====================================
void mpuWriteReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

bool initMPU6050() {
  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(400000); // 400 kHz Fast I2C
  delay(50);

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B);
  Wire.write(0x00); // Wake up
  if (Wire.endTransmission() != 0) return false;

  mpuWriteReg(0x1A, 0x03); // DLPF ~44 Hz (meredam getaran motor!)
  mpuWriteReg(0x1B, 0x00); // Gyro ±250 deg/s (131 LSB/(deg/s))
  mpuWriteReg(0x1C, 0x00); // Accel ±2g
  return true;
}

bool readMPU6050(float &accAngleDeg, float &gyroDegPerSec) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, (uint8_t)14, (uint8_t)true) != 14) return false;

  int16_t ax = (Wire.read() << 8) | Wire.read();
  int16_t ay = (Wire.read() << 8) | Wire.read();
  int16_t az = (Wire.read() << 8) | Wire.read();
  Wire.read(); Wire.read(); // skip temp
  int16_t gx = (Wire.read() << 8) | Wire.read();
  int16_t gy = (Wire.read() << 8) | Wire.read();
  int16_t gz = (Wire.read() << 8) | Wire.read();
  (void)gz;

  if (!USE_PITCH_Y_AXIS) {
    accAngleDeg   = atan2((float)ax, sqrt((float)ay * ay + (float)az * az)) * 180.0f / PI;
    gyroDegPerSec = -((float)gy / 131.0f);
  } else {
    accAngleDeg   = atan2((float)ay, sqrt((float)ax * ax + (float)az * az)) * 180.0f / PI;
    gyroDegPerSec = ((float)gx / 131.0f);
  }

  if (INVERT_ANGLE_SIGN) {
    accAngleDeg   = -accAngleDeg;
    gyroDegPerSec = -gyroDegPerSec;
  }
  return true;
}

void calibrateGyro() {
  Serial.println("Kalibrasi Gyro 2 detik... JAGA ROBOT DIAM!");
  float sumGyro = 0.0f;
  float sumAcc  = 0.0f;
  int samples   = 400;
  int valid     = 0;

  for (int i = 0; i < samples; i++) {
    float a, g;
    if (readMPU6050(a, g)) {
      sumAcc  += a;
      sumGyro += g;
      valid++;
    }
    delay(5);
  }

  if (valid > 0) {
    gyroBias = sumGyro / valid;
    estAngle = sumAcc / valid;
  }
  Serial.printf("Kalibrasi selesai! GyroBias=%.3f deg/s | SudutAwal=%.2f deg\n", gyroBias, estAngle);
}

// ======================= FUNGSI MOTOR L298N ================================
void writePwm(int pin, int pwmVal) {
  pwmVal = constrain(pwmVal, 0, 255);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(pin, pwmVal);
#else
  int ch = (pin == PIN_ENA) ? 0 : 1;
  ledcWrite(ch, pwmVal);
#endif
}

int applyDeadzone(float rawCmd) {
  if (fabs(rawCmd) < 2.0f) return 0;
  int sign = (rawCmd > 0) ? 1 : -1;
  int mag  = (int)fabs(rawCmd) + minPwmDeadzone;
  mag = constrain(mag, 0, 255);
  return sign * mag;
}

void setMotors(int leftCmd, int rightCmd) {
  if (INVERT_LEFT_MOTOR)  leftCmd  = -leftCmd;
  if (INVERT_RIGHT_MOTOR) rightCmd = -rightCmd;

  leftCmd  = constrain(leftCmd, -255, 255);
  rightCmd = constrain(rightCmd, -255, 255);
  lastPwmL = leftCmd;
  lastPwmR = rightCmd;

  // Motor Kiri
  if (leftCmd > 0) {
    digitalWrite(PIN_IN1, HIGH); digitalWrite(PIN_IN2, LOW);
  } else if (leftCmd < 0) {
    digitalWrite(PIN_IN1, LOW);  digitalWrite(PIN_IN2, HIGH);
  } else {
    digitalWrite(PIN_IN1, LOW);  digitalWrite(PIN_IN2, LOW);
  }
  writePwm(PIN_ENA, abs(leftCmd));

  // Motor Kanan
  if (rightCmd > 0) {
    digitalWrite(PIN_IN3, HIGH); digitalWrite(PIN_IN4, LOW);
  } else if (rightCmd < 0) {
    digitalWrite(PIN_IN3, LOW);  digitalWrite(PIN_IN4, HIGH);
  } else {
    digitalWrite(PIN_IN3, LOW);  digitalWrite(PIN_IN4, LOW);
  }
  writePwm(PIN_ENB, abs(rightCmd));
}

// ======================= SIMPAN / MUAT PID (NVS FLASH) =====================
void loadParams() {
  prefs.begin("balbot", true);
  Kp             = prefs.getFloat("kp", Kp);
  Ki             = prefs.getFloat("ki", Ki);
  Kd             = prefs.getFloat("kd", Kd);
  setpointOffset = prefs.getFloat("off", setpointOffset);
  minPwmDeadzone = prefs.getInt("dz", minPwmDeadzone);
  prefs.end();
}

void saveParams() {
  prefs.begin("balbot", false);
  prefs.putFloat("kp", Kp);
  prefs.putFloat("ki", Ki);
  prefs.putFloat("kd", Kd);
  prefs.putFloat("off", setpointOffset);
  prefs.putInt("dz", minPwmDeadzone);
  prefs.end();
}

// ======================= HALAMAN WEB REMOTE SMARTPHONE =====================
const char HTML_PAGE[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="id">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1,user-scalable=no">
<title>Self-Balancing Robot Remote</title>
<style>
  body{margin:0;padding:14px;background:#0b1220;color:#e2e8f0;font-family:system-ui,sans-serif;text-align:center}
  h2{margin:0 0 8px;color:#4ade80;font-size:18px}
  .stats{display:flex;justify-content:center;gap:10px;margin-bottom:12px;font-size:13px}
  .pill{background:#132033;border:1px solid #243b57;border-radius:8px;padding:6px 10px}
  .grid{display:grid;grid-template-columns:repeat(3,86px);gap:10px;justify-content:center;margin:12px auto}
  .btn{height:68px;border:none;border-radius:14px;background:#1e293b;color:#fff;font-size:16px;font-weight:700;border:1px solid #334155;touch-action:none}
  .btn:active,.btn.on{background:#16a34a;border-color:#4ade80}
  .stop{background:#7f1d1d;border-color:#ef4444}
  .card{max-width:340px;margin:12px auto;background:#111c2d;border:1px solid #22354f;border-radius:12px;padding:12px;text-align:left}
  .row{display:flex;justify-content:space-between;align-items:center;margin:8px 0;font-size:13px}
  input[type=number]{width:82px;padding:5px;border-radius:6px;border:1px solid #334155;background:#0b1220;color:#38bdf8;font-weight:700;text-align:right}
  .act{width:100%;padding:10px;border:none;border-radius:8px;font-weight:700;margin-top:8px;cursor:pointer}
  .apply{background:#0284c7;color:#fff}
  .save{background:#16a34a;color:#fff}
</style>
</head>
<body>
  <h2>🤖 Self-Balancing Robot Remote</h2>
  <div class="stats">
    <div class="pill">Sudut: <b id="ang">0.0°</b></div>
    <div class="pill">PWM: <b id="pwm">0</b></div>
    <div class="pill">Status: <b id="st">OK</b></div>
  </div>

  <div class="grid">
    <div></div>
    <button class="btn" ontouchstart="cmd('fwd')" ontouchend="cmd('stop')" onmousedown="cmd('fwd')" onmouseup="cmd('stop')">▲<br>Maju</button>
    <div></div>
    <button class="btn" ontouchstart="cmd('left')" ontouchend="cmd('stop')" onmousedown="cmd('left')" onmouseup="cmd('stop')">◀<br>Kiri</button>
    <button class="btn stop" onclick="cmd('stop')">■<br>STOP</button>
    <button class="btn" ontouchstart="cmd('right')" ontouchend="cmd('stop')" onmousedown="cmd('right')" onmouseup="cmd('stop')">▶<br>Kanan</button>
    <div></div>
    <button class="btn" ontouchstart="cmd('back')" ontouchend="cmd('stop')" onmousedown="cmd('back')" onmouseup="cmd('stop')">▼<br>Mundur</button>
    <div></div>
  </div>

  <div class="card">
    <div style="font-weight:700;color:#93c5fd;margin-bottom:6px">🎛️ Live PID Tuning (Tanpa Upload Ulang!)</div>
    <div class="row"><span>Kp (Proportional)</span><input id="kp" type="number" step="0.5"></div>
    <div class="row"><span>Ki (Integral)</span><input id="ki" type="number" step="1"></div>
    <div class="row"><span>Kd (Derivative)</span><input id="kd" type="number" step="0.05"></div>
    <div class="row"><span>Setpoint Offset (°)</span><input id="off" type="number" step="0.1"></div>
    <div class="row"><span>Min PWM Deadzone</span><input id="dz" type="number" step="5"></div>
    <button class="act apply" onclick="applyPid(false)">Terapkan Sekarang</button>
    <button class="act save" onclick="applyPid(true)">💾 Simpan Permanen ke ESP32</button>
    <div id="msg" style="font-size:12px;color:#4ade80;margin-top:6px;text-align:center"></div>
  </div>

<script>
function cmd(c){ fetch('/cmd?c=' + c).catch(()=>{}); }
function loadState(){
  fetch('/state').then(r=>r.json()).then(d=>{
    document.getElementById('ang').textContent = d.ang.toFixed(1)+'°';
    document.getElementById('pwm').textContent = d.pwm;
    document.getElementById('st').textContent = d.fall ? 'JATUH' : 'SEIMBANG';
    if(!window._init){
      window._init = true;
      document.getElementById('kp').value = d.kp;
      document.getElementById('ki').value = d.ki;
      document.getElementById('kd').value = d.kd;
      document.getElementById('off').value = d.off;
      document.getElementById('dz').value = d.dz;
    }
  }).catch(()=>{});
}
function applyPid(save){
  const q = `kp=${kp.value}&ki=${ki.value}&kd=${kd.value}&off=${off.value}&dz=${dz.value}&save=${save?1:0}`;
  fetch('/pid?' + q).then(r=>r.text()).then(t=>{
    document.getElementById('msg').textContent = t;
    setTimeout(()=>document.getElementById('msg').textContent='', 2500);
  });
}
setInterval(loadState, 300);
loadState();
</script>
</body>
</html>
)rawliteral";

void setupWebServer() {
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  Serial.print("Wi-Fi AP Aktif! SSID: ");
  Serial.print(AP_SSID);
  Serial.print(" | Buka di HP: http://");
  Serial.println(WiFi.softAPIP());

  server.on("/", []() {
    server.send_P(200, "text/html", HTML_PAGE);
  });

  server.on("/cmd", []() {
    String c = server.arg("c");
    if (c == "fwd")       { remotePitchCmd =  moveTiltDeg; remoteTurnCmd = 0; }
    else if (c == "back") { remotePitchCmd = -moveTiltDeg; remoteTurnCmd = 0; }
    else if (c == "left") { remotePitchCmd = 0;            remoteTurnCmd =  turnPwmAmt; }
    else if (c == "right"){ remotePitchCmd = 0;            remoteTurnCmd = -turnPwmAmt; }
    else                  { remotePitchCmd = 0;            remoteTurnCmd = 0; }
    server.send(200, "text/plain", "OK");
  });

  server.on("/pid", []() {
    if (server.hasArg("kp"))  Kp             = server.arg("kp").toFloat();
    if (server.hasArg("ki"))  Ki             = server.arg("ki").toFloat();
    if (server.hasArg("kd"))  Kd             = server.arg("kd").toFloat();
    if (server.hasArg("off")) setpointOffset = server.arg("off").toFloat();
    if (server.hasArg("dz"))  minPwmDeadzone = server.arg("dz").toInt();
    pidIntegral = 0.0f;

    if (server.arg("save") == "1") {
      saveParams();
      server.send(200, "text/plain", "✅ Tersimpan permanen ke Flash ESP32!");
    } else {
      server.send(200, "text/plain", "✅ Parameter PID diterapkan!");
    }
  });

  server.on("/state", []() {
    char buf[180];
    snprintf(buf, sizeof(buf),
      "{\"ang\":%.2f,\"pwm\":%d,\"fall\":%d,\"kp\":%.2f,\"ki\":%.2f,\"kd\":%.2f,\"off\":%.2f,\"dz\":%d}",
      estAngle, (lastPwmL + lastPwmR) / 2, isFallen ? 1 : 0, Kp, Ki, Kd, setpointOffset, minPwmDeadzone);
    server.send(200, "application/json", buf);
  });

  server.begin();
}

// ======================= SETUP & LOOP UTAMA (200 Hz) =======================
void setup() {
  Serial.begin(115200);
  delay(300);

  pinMode(PIN_IN1, OUTPUT);
  pinMode(PIN_IN2, OUTPUT);
  pinMode(PIN_IN3, OUTPUT);
  pinMode(PIN_IN4, OUTPUT);

#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(PIN_ENA, PWM_FREQ, PWM_RES);
  ledcAttach(PIN_ENB, PWM_FREQ, PWM_RES);
#else
  ledcSetup(0, PWM_FREQ, PWM_RES);
  ledcAttachPin(PIN_ENA, 0);
  ledcSetup(1, PWM_FREQ, PWM_RES);
  ledcAttachPin(PIN_ENB, 1);
#endif
  setMotors(0, 0);

  loadParams();

  if (!initMPU6050()) {
    Serial.println("[ERROR] MPU6050 tidak ditemukan! Periksa kabel SDA(21), SCL(20), 3V3, GND.");
    while (true) { delay(500); }
  }

  calibrateGyro();
  setupWebServer();
  lastLoopUs = micros();
}

void loop() {
  server.handleClient();

  unsigned long nowUs = micros();
  if (nowUs - lastLoopUs < LOOP_US) return;
  float dt = (nowUs - lastLoopUs) / 1000000.0f;
  lastLoopUs = nowUs;

  // 1. Baca MPU6050 + Complementary Filter
  float accAngle = 0.0f, gyroRate = 0.0f;
  if (!readMPU6050(accAngle, gyroRate)) return;

  estGyroRate = gyroRate - gyroBias;
  estAngle = alphaFilter * (estAngle + estGyroRate * dt) + (1.0f - alphaFilter) * accAngle;

  // 2. Safety Cutoff jika terjatuh (> 45 deg), otomatis aktif lagi saat ditegakkan (< 12 deg)
  if (fabs(estAngle - setpointOffset) > maxFallAngle) {
    isFallen = true;
  } else if (isFallen && fabs(estAngle - setpointOffset) < 12.0f) {
    isFallen = false;
    pidIntegral = 0.0f;
  }

  if (isFallen) {
    setMotors(0, 0);
    return;
  }

  // 3. Hitung PID Keseimbangan
  float targetAngle = setpointOffset + remotePitchCmd;
  float error = estAngle - targetAngle;

  pidIntegral += error * dt;
  pidIntegral = constrain(pidIntegral, -15.0f, 15.0f); // Anti-windup

  float pidOutput = (Kp * error) + (Ki * pidIntegral) + (Kd * estGyroRate);

  // 4. Kompensasi Deadzone L298N + Mixing Belok Differential
  int basePwm = applyDeadzone(pidOutput);
  int leftPwm  = basePwm + remoteTurnCmd;
  int rightPwm = basePwm - remoteTurnCmd;

  setMotors(leftPwm, rightPwm);
}
```

## 10. Prosedur Perakitan dan Pengujian Bertahap (Tim 3 Orang)

1. **Tahap 1 — Cetak 3D & Mekanik (Orang 1):** Cetak 5 part STL (`Brim 3 mm`, `Wall 3`, `Infill 20%`, `Support Off`), rakit 2× Bracket Motor v4 ke Pelat 1 (`4× Baut M3×10/12 mm + Mur M3`), pasang 2× Motor DC (`4× Baut M3×25 mm + Mur M3`) + Roda, dan susun 8× Spacer Kuningan 40 mm.
2. **Tahap 2 — Solder PCB Bolong & Daya (Orang 2):** Solder kapasitor 100 nF + kabel motor, pasang Saklar Merah 2 Kaki (seri di `+7.4V`), jepit Elko 470–1000 µF pada skrup `+12V` & `GND` L298N, kalibrasi Buck LM2596 ke **`5.00V`**, solder Female/Male Header & rel *Common GND* pada PCB bolong, lalu uji bebas *short* dengan multimeter.
3. **Tahap 3 — Uji Hardware Awal (`01_test_hardware_awal.ino`, Orang 3):** Cek deteksi I2C MPU6050 (`0x68`), verifikasi sumbu miring (`X`/`Y`), dan uji arah putar motor kiri & kanan lewat Serial Monitor (`115200 baud`).
4. **Tahap 4 — Integrasi & Tuning PID (`02_self_balancing_robot.ino`, Ber-3):** Sesuaikan 4 flag orientasi di atas kode, upload ke ESP32-S3, konek HP ke `SelfBalanceBot_AP` → `http://192.168.4.1`, set **Setpoint Offset**, lalu *tuning* bertahap $K_p \rightarrow K_d \rightarrow K_i$ dan simpan ke Flash ESP32-S3.
5. **Tahap 5 — Pengujian Lintasan:** Uji berdiri mandiri tanpa penyangga di titik *start*, maju lurus ke Checkpoint 1, melewati kelokan ke Checkpoint 2, hingga mencapai Checkpoint 3.
<!--
## 11. Hasil Pengujian dan Analisis

*(Diisi setelah pengujian aktual dilakukan)*

### 11.1 Hasil Pengujian Sensor

| No. | Kondisi | Hasil Pembacaan | Keterangan |
| ----- | ----- | ----- | ----- |
| 1 | Robot tegak | [ ]° | [Berhasil/Gagal] |
| 2 | Robot miring ke depan | [ ]° | [Berhasil/Gagal] |
| 3 | Robot miring ke belakang | [ ]° | [Berhasil/Gagal] |
| 4 | Robot dalam kondisi diam | [ ]° | [Berhasil/Gagal] |

### 11.2 Hasil Tuning PID

| Percobaan | $K_p$ | $K_i$ | $K_d$ | Setpoint Offset | Hasil |
| ----- | ----- | ----- | ----- | ----- | ----- |
| 1 | [ ] | 0 | 0 | [ ]° | [ ] |
| 2 | [ ] | 0 | [ ] | [ ]° | [ ] |
| 3 | [ ] | [ ] | [ ] | [ ]° | [ ] |
| **Final** | **[ ]** | **[ ]** | **[ ]** | **[ ]°** | **[ ]** |

### 11.3 Grafik Serial Plotter

*[Sematkan gambar `assets/serial_plotter.png` dan analisis kestabilan sudut aktual terhadap setpoint]*

### 11.4 Hasil Pengujian Lintasan

| Pengujian | Hasil | Keterangan |
| ----- | ----- | ----- |
| Berdiri di titik *start* tanpa penyangga (Nilai 80) | [Berhasil/Gagal] | [Catatan] |
| Checkpoint 1 — Gerakan maju (Nilai 85) | [Berhasil/Gagal] | [Catatan] |
| Checkpoint 2 — Melewati kelokan (Nilai 90) | [Berhasil/Gagal] | [Catatan] |
| Checkpoint 3 — Penyelesaian lintasan (Nilai 100) | [Berhasil/Gagal] | [Catatan] |

### 11.5 Evaluasi Kendala

| Kendala | Penyebab yang Ditemukan | Solusi |
| ----- | ----- | ----- |
| Motor tidak merespons PWM rendah | [Hasil pemeriksaan] | [Solusi aktual] |
| Robot berosilasi | [Hasil pemeriksaan] | [Solusi aktual] |
| Pembacaan IMU tidak stabil | [Hasil pemeriksaan] | [Solusi aktual] |
| ESP32-S3 mengalami restart | [Hasil pemeriksaan] | [Solusi aktual] |
| Robot sulit berbelok | [Hasil pemeriksaan] | [Solusi aktual] |
-->
## 12. Troubleshooting dan Reproducibility Notes

| Gejala | Pemeriksaan |
| ----- | ----- |
| **MPU6050 tidak terdeteksi** | Periksa `SDA` (GPIO 21), `SCL` (GPIO 20), `3V3`, `GND`, solderan header PCB bolong, dan alamat I2C (`0x68`) |
| **Sudut sensor terbalik / salah sumbu** | Ubah `USE_PITCH_Y_AXIS` atau `INVERT_ANGLE_SIGN` di bagian atas `02_self_balancing_robot.ino` |
| **Motor tidak bergerak** | Pastikan jumper `ENA` & `ENB` L298N sudah dilepas, cek tegangan `+12V` L298N, dan cek posisi Saklar Merah |
| **Motor berputar ke arah salah** | Ubah `INVERT_LEFT_MOTOR` / `INVERT_RIGHT_MOTOR` di kode atau tukar kabel `OUT1↔OUT2` / `OUT3↔OUT4` |
| **Robot langsung jatuh** | Pastikan saat miring ke depan kedua roda berputar maju (mengejar arah jatuh) sebelum *tuning* PID |
| **ESP32-S3 restart saat motor aktif** | Cek output Buck Converter tepat `5.00V`, cek kapasitor Elko pada `+12V–GND` L298N, dan pastikan *Common GND* tersolder kuat |
| **Halaman `192.168.4.1` tidak terbuka** | Matikan Data Seluler (4G/5G) di HP, pilih *Tetap Terhubung* pada Wi-Fi `SelfBalanceBot_AP`, dan gunakan `http://` (bukan `https://`) |

## 13. Kesimpulan

## 14. Video Demonstrasi

- **Tautan Video:** [(https://drive.google.com/drive/folders/1Z4vGGT72TpW0L-9kcF3nT_nmV9QPrPJo?usp=sharing)]

## 15. Referensi

1. Espressif Systems. *ESP32-S3 Technical Reference Manual & ESP32 Arduino Core 3.x Migration Guide*.
2. TDK InvenSense. *MPU-6050 Six-Axis (Gyro + Accelerometer) Product Specification*.
3. STMicroelectronics. *L298 Dual Full-Bridge Driver Datasheet*.
4. Åström, K. J., & Murray, R. M. *Feedback Systems: An Introduction for Scientists and Engineers*. Princeton University Press.

### Repository Information

- **Repository Name:** `FP-Embed-SelfBalancingRobot-Kelompok29`
- **Last Updated:** 11 Desember 2026
- **Project Status:** `[Development / Testing / Completed]`
