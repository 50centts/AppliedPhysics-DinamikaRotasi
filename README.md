# Dinamika Rotasi - Analisis Rasio Gear pada Sepeda - Teknik Instrumentasi Institut Teknologi Sepuluh Nopember

Proyek ini memodelkan dan mensimulasikan **dinamika rotasi sistem transmisi rantai gear pada sepeda** untuk mengevaluasi kompromi antara torsi penggerak roda ($\tau_{\text{roda}}$), percepatan sudut ($\alpha_{\text{roda}}$), kecepatan sudut ($\omega_{\text{roda}}$), dan kecepatan linear ($v$) di bawah pengaruh hambatan aerodinamika dan gelinding kuadratik.

---

## Struktur Repository

```text
01_dinamika_rotasi_sepeda/
├── README.md
├── simulasi.py          # Mesin simulasi RK4, uji verifikasi, & ekspor CSV
├── validasi_matlab.m    # Validasi silang solver ode45 MATLAB vs Python RK4
├── plot.gp              # Skrip Gnuplot untuk menghasilkan 3 grafik PNG
├── grafik/
│   ├── grafik1_variasi_gear.png
│   ├── grafik2_variasi_torsi.png
│   └── grafik3_validasi_matlab.png
└── laporan.tex          # Laporan ilmiah lengkap (format 1 kolom LaTeX)
```

---

## Cara Mengubah Parameter Simulasi

Buka `simulasi.py` dan ubah dictionary `PARAM_DEFAULT` di bagian atas file:
- `N_depan` (default `42`): jumlah gigi *chainring* depan.
- `N_belakang` (default `21`): jumlah gigi sproket belakang.
- `R_roda` (default `0.34` m): jari-jari efektif roda belakang.
- `massa_total` (default `75.0` kg): massa gabungan pengendara dan sepeda.
- `tau_pedal` (default `25.0` N·m): torsi kayuhan rata-rata.
- `eta_transmisi` (default `0.96`): efisiensi mekanis rantai.
- `c_hambat` (default `0.25` N·s²/m²): koefisien hambat aerodinamika & gelinding.

Variasi terkontrol diatur melalui `VARIASI_GEAR_BELAKANG = [28, 21, 14]` dan `VARIASI_TORSI_PEDAL = [15.0, 25.0, 35.0]`. *(Jika mengubah `PARAM_DEFAULT`, samakan juga nilainya di `validasi_matlab.m` sebelum validasi).*

---

## Cara Menjalankan
```powershell
git clone https://github.com/50centts/AppliedPhysics-DinamikaRotasi.git
cd AppliedPhysics-DinamikaRotasi
```

```powershell
# 1. Simulasi & verifikasi di Python (menghasilkan CSV di output_simulasi/)
python simulasi.py

# 2. Validasi silang di MATLAB (opsional, jalankan di Command Window MATLAB)
#    validasi_matlab

# 3. Buat 3 grafik PNG di folder grafik/
gnuplot plot.gp

# 4. Compile laporan LaTeX (atau unggah laporan.tex + grafik/ ke Overleaf)
pdflatex laporan.tex
pdflatex laporan.tex
```

---

## Ringkasan Hasil Verifikasi & Simulasi
- **Error RK4 vs Analitik (kasus ideal `c_hambat = 0`):** `1.565e-12 %`
- **Selisih Kekekalan Daya (`P_in_efektif - P_out`):** `0.000 W`
- **Variasi Gear pada `t = 10 s` (`tau_pedal = 25 N·m`):**
  - `42/28` ($i = 1{,}50$): $\alpha_0 = 1{,}816\text{ rad/s}^2$, $v(10\text{ s}) = 5{,}789\text{ m/s}$
  - `42/21` ($i = 2{,}00$): $\alpha_0 = 1{,}362\text{ rad/s}^2$, $v(10\text{ s}) = 4{,}410\text{ m/s}$
  - `42/14` ($i = 3{,}00$): $\alpha_0 = 0{,}908\text{ rad/s}^2$, $v(10\text{ s}) = 2{,}987\text{ m/s}$
