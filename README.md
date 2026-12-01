# Simulasi Kendali Pelacakan Lintasan Robot Differential-Drive

**Live Demo (Streamlit):** https://robotika-diff-drive.streamlit.app/

Simulasi ini memodelkan kendali pelacakan lintasan (*trajectory tracking*) robot *differential-drive* berbasis model dinamik dengan input tegangan motor DC (12V).

---

## 1. Dasar Teori & Arsitektur Sistem Kendali

Sistem menggunakan struktur kendali bertingkat (*cascade control*):

1. **Trajectory Generator:** Menghasilkan posisi, orientasi, dan kecepatan referensi (`x_ref`, `y_ref`, `theta_ref`, `v_ref`, `omega_ref`) untuk lintasan **Garis Lurus**, **Lingkaran**, **Gelombang S (Belok Kiri-Kanan)**, dan **Angka 8 (Figure-8)**.
2. **Kontroler Kinematik (Metode Kanayama):** Mengubah *error* posisi dan orientasi pada kerangka lokal robot menjadi perintah kecepatan sudut roda kanan dan kiri (`wR_ref`, `wL_ref`) menggunakan gain `Kx`, `Ky`, dan `Ktheta`.
3. **Kontroler PI Kecepatan Roda:** Menghitung tegangan input motor DC kanan dan kiri (`V_R`, `V_L`) berdasarkan *error* kecepatan roda (`Kp = 2.0`, `Ki = 5.0` sebagai nilai awal), dilengkapi *anti-windup clamping* dan batas saturasi `+-12 V`.
4. **Model Dinamik Robot + Motor DC:** Mengintegrasikan persamaan diferensial arus jangkar (`R`, `La`, `Ke`, `Kt`), torsi motor, inersia ekuivalen roda & bodi robot (`m`, `I`, `r`, `L`, `J`, `b`), serta gangguan torsi beban (`tau_load`) menggunakan metode numerik **Runge-Kutta Orde 4 (RK4)** dengan `dt = 0.005 s`.

---

## 2. Penjelasan Metrik Evaluasi (RMSE & Max Error)

Di bagian atas dashboard terdapat 4 kotak metrik untuk mengevaluasi performa kontroler:

- **RMSE Posisi (m):** *Root Mean Square Error* jarak antara posisi aktual robot `(x, y)` dan posisi referensi `(x_ref, y_ref)` sepanjang waktu simulasi. Semakin kecil nilainya, semakin akurat robot mengikuti jalur.
- **Max Error Posisi (m):** Simpangan jarak terbesar yang pernah terjadi selama simulasi (biasanya muncul di awal jika posisi start melenceng).
- **RMSE Orientasi (deg):** Rata-rata akar kuadrat *error* sudut hadap (`theta_ref - theta`) dalam derajat.
- **RMSE Kecepatan Roda Kanan & Kiri (rad/s):** Mengukur seberapa cepat dan akurat kontroler PI menjaga kecepatan putar roda aktual (`wR`, `wL`) mengikuti perintah dari kontroler kinematik, termasuk saat terjadi gangguan beban.

---

## 3. Panduan Fitur Dashboard

### A. Panel Kiri (Sidebar) — Pengaturan Skenario
- **Skenario Lintasan:** Pilih **Garis Lurus**, **Lingkaran**, **Gelombang S**, atau **Angka 8**, lalu atur durasi simulasi, kecepatan referensi, dan radius/skala lintasan.
- **Kondisi Awal Robot (`x0`, `y0`, `theta0`):** Mengatur posisi dan arah hadap awal robot. Misalnya `y0 = -0.4 m` dan `theta0 = 30 deg` untuk menguji apakah robot mampu berkonvergensi kembali ke lintasan dari kondisi melenceng.
- **Gangguan Beban (*Load Disturbance*):** Mengatur rentang waktu munculnya gangguan (misal detik ke-4 s/d ke-6) serta besar torsi beban (`N.m`) pada roda kanan atau kiri.
- **Parameter Kontroler:** Nilai awal bawaan adalah `Kp = 2.0`, `Ki = 5.0` (PI) dan `Kx = 1.5`, `Ky = 2.0`, `Ktheta = 2.0` (Kinematik).

### B. Animasi Pergerakan Robot (2D Top-Down)
- Menampilkan bodi robot tampak atas (lingkaran biru), roda kiri-kanan, panah arah hadap (*heading*), lintasan referensi (putus-putus), dan jejak aktual robot.
- Dilengkapi tombol **Play/Pause**, **Reset**, pilihan kecepatan (**0.5x**, **1x**, **2x**), *slider* waktu, serta pembacaan *real-time* nilai `x`, `y`, `theta`, `wL`, dan `wR`.

### C. Grafik Analisis & Unduh PNG
1. **Lintasan Bidang XY:** Perbandingan jalur aktual vs referensi dengan rasio 1:1.
2. **Error Posisi & Orientasi:** Grafik *tracking error* terhadap waktu (area oranye menandakan waktu aktifnya gangguan beban).
3. **Kecepatan Roda & Tegangan Motor DC:** Menampilkan `wR`, `wL` aktual vs referensi serta tegangan `V_R`, `V_L` (dibatasi `+-12 V`).
- Setiap grafik memiliki tombol **Unduh PNG** untuk langsung disimpan ke komputer dan dimasukkan ke laporan.

> **Catatan Sesi Publik:** Setiap pengunjung yang membuka link Streamlit memiliki sesi terpisah di browser masing-masing. Perubahan parameter dan hasil unduhan PNG bersifat individual dan tidak saling memengaruhi.

---

## 4. Cara Menjalankan Secara Lokal

1. Buka **CMD** atau **PowerShell**, lalu masuk ke folder proyek:
   ```powershell
   cd "C:\Users\LENOVO\OneDrive\Documents\KULIAH\Robotika\laprak & tugas\tugas teori\simulasi_robotika"
   ```
2. Install dependensi (jika belum):
   ```powershell
   pip install -r requirements.txt
   ```
3. Jalankan dashboard Streamlit:
   ```powershell
   streamlit run app.py
   ```
