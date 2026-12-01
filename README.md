# Simulasi Kendali Pelacakan Lintasan Robot Differential-Drive

**Live Demo (Streamlit):** https://robotika-diff-drive.streamlit.app/

Simulasi ini memodelkan kendali pelacakan lintasan robot *differential-drive* berbasis model dinamik dengan input tegangan motor DC (12V). Struktur kendali menggunakan arsitektur bertingkat (*cascade control*):
1. **Kontroler Kinematik (Kanayama):** Menghitung referensi kecepatan roda berdasarkan *error* posisi dan orientasi.
2. **Kontroler PI Kecepatan Roda:** Menghitung tegangan motor DC (dengan *anti-windup* dan saturasi +-12V).
3. **Model Dinamik + Motor DC:** Solver numerik RK4 dengan dukungan injeksi gangguan beban (*load disturbance*).

## Cara Menjalankan

1. Buka **CMD** atau **PowerShell**.
2. Masuk ke folder tempat `simulasi_robotika` berada:
   ```powershell
   cd "C:\Users\LENOVO\OneDrive\Documents\KULIAH\Robotika\laprak & tugas\tugas teori"
   ```
3. Jalankan dashboard Streamlit:
   ```powershell
   streamlit run simulasi_robotika/app.py
   ```
4. Browser akan terbuka otomatis di `http://localhost:8501`.

## Panduan Penggunaan Dashboard

- **Sidebar (Panel Kiri):**
  - **Skenario Lintasan:** Pilih **Garis Lurus** atau **Lingkaran**, atur durasi, kecepatan referensi, dan radius lingkaran.
  - **Kondisi Awal Robot:** Ubah `x0`, `y0`, dan `theta0` untuk menguji konvergensi robot saat mulai dari posisi melenceng.
  - **Gangguan Beban:** Atur rentang waktu munculnya gangguan (misal detik ke-4 s/d ke-6) serta besar torsi beban pada roda kanan/kiri.
  - **Parameter Kontroler:** Gunakan nilai *default* awal (`Kp = 2.0`, `Ki = 5.0`) atau ubah untuk melihat perbandingan respons.
- **Animasi 2D Top-Down:** Tekan **Play** untuk melihat pergerakan robot secara *real-time* beserta arah hadap (*heading*) dan jejak lintasan.
- **Unduh Grafik:** Setiap grafik (Lintasan XY, Tracking Error, Kecepatan & Tegangan) memiliki tombol **Unduh PNG** untuk langsung dimasukkan ke laporan.
