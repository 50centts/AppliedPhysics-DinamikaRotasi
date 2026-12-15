# Skrip Gnuplot — Dinamika Rotasi Rasio Gear Sepeda
# Jalankan dari folder 01_dinamika_rotasi_sepeda/:
#   gnuplot plot.gp

set datafile separator ","
set grid lw 1 lc rgb "#dddddd"
set key top left box opaque

system("mkdir grafik 2>nul")

# ------------------------------------------------------------------------------
# Grafik 1: Kecepatan Linear Sepeda v(t) untuk Variasi Rasio Gear (N_belakang)
# ------------------------------------------------------------------------------
set terminal pngcairo size 900,550 enhanced font "Arial,11"
set output "grafik/grafik1_variasi_gear.png"
set title "Pengaruh Rasio Gear terhadap Kecepatan Linear Sepeda v(t)"
set xlabel "Waktu t (s)"
set ylabel "Kecepatan Linear v (m/s)"

plot "output_simulasi/simulasi_gear_42_28.csv" every ::1 using 1:4 with lines lw 2.5 lc rgb "#1f77b4" title "Gear 42/28 (i = 1.50)", \
     "output_simulasi/simulasi_gear_42_21.csv" every ::1 using 1:4 with lines lw 2.5 lc rgb "#ff7f0e" title "Gear 42/21 (i = 2.00)", \
     "output_simulasi/simulasi_gear_42_14.csv" every ::1 using 1:4 with lines lw 2.5 lc rgb "#2ca02c" title "Gear 42/14 (i = 3.00)"

# ------------------------------------------------------------------------------
# Grafik 2: Percepatan Sudut Roda alpha(t) untuk Variasi Torsi Kayuhan
# ------------------------------------------------------------------------------
set output "grafik/grafik2_variasi_torsi.png"
set title "Pengaruh Torsi Kayuhan terhadap Percepatan Sudut Roda"
set xlabel "Waktu t (s)"
set ylabel "Percepatan Sudut alpha (rad/s^2)"
set key top right box opaque

plot "output_simulasi/simulasi_torsi_15.csv" every ::1 using 1:5 with lines lw 2.5 lc rgb "#d62728" title "Torsi Pedal 15 N.m", \
     "output_simulasi/simulasi_torsi_25.csv" every ::1 using 1:5 with lines lw 2.5 lc rgb "#9467bd" title "Torsi Pedal 25 N.m", \
     "output_simulasi/simulasi_torsi_35.csv" every ::1 using 1:5 with lines lw 2.5 lc rgb "#8c564b" title "Torsi Pedal 35 N.m"

# ------------------------------------------------------------------------------
# Grafik 3: Validasi Silang Python (RK4) vs Pembanding (MATLAB ode45 / Analitik)
# ------------------------------------------------------------------------------
set output "grafik/grafik3_validasi_matlab.png"
set title "Validasi Kecepatan Linear: Simulasi Python (RK4) vs Pembanding"
set xlabel "Waktu t (s)"
set ylabel "Kecepatan Linear v (m/s)"
set key top left box opaque

plot "output_simulasi/validasi_python_vs_matlab.csv" every ::1 using 1:4 with lines lw 3.0 lc rgb "#1f77b4" title "Python (RK4, dengan hambatan)", \
     "output_simulasi/validasi_python_vs_matlab.csv" every ::10 using 1:5 with points pt 7 ps 1.1 lc rgb "#d62728" title "Pembanding (MATLAB ode45 / Analitik)"
