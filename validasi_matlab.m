% Validasi Silang Model Dinamika Rotasi: MATLAB (ode45) vs Python (RK4)
% Jalankan di MATLAB dari folder 01_dinamika_rotasi_sepeda/:
%   validasi_matlab

clear; clc;

% 1. Parameter (harus sama dengan PARAM_DEFAULT di simulasi.py)
N_depan       = 42;
N_belakang    = 21;
R_roda        = 0.34;    % m
massa_total   = 75.0;    % kg
I_roda        = 0.14;    % kg.m^2
tau_pedal     = 25.0;    % N.m
eta_transmisi = 0.96;
c_hambat      = 0.25;    % N.s^2/m^2

i     = N_depan / N_belakang;
I_eq  = I_roda + massa_total * R_roda^2;
tau_r = eta_transmisi * (tau_pedal / i);

% 2. Baca hasil simulasi Python (Gear 42/21)
py_data = readtable('output_simulasi/simulasi_gear_42_21.csv');
t_py    = py_data.t;
w_py    = py_data.omega_roda;
v_py    = py_data.v_linear;

% 3. Selesaikan ODE secara independen di MATLAB menggunakan ode45
ode_rotasi = @(t, w) (tau_r - c_hambat * (w.^2) * (R_roda^3)) / I_eq;
opts = odeset('RelTol', 1e-9, 'AbsTol', 1e-11);
[~, w_matlab] = ode45(ode_rotasi, t_py, 0.0, opts);
v_matlab = w_matlab * R_roda;

% 4. Hitung metrik validasi (Error Mutlak, Error Relatif %, RMSE)
err_abs_w = abs(w_py - w_matlab);
err_rel_w = zeros(size(w_py));
idx_nz    = w_matlab > 1e-9;
err_rel_w(idx_nz) = (err_abs_w(idx_nz) ./ w_matlab(idx_nz)) * 100;

rmse_w = sqrt(mean((w_py - w_matlab).^2));
rmse_v = sqrt(mean((v_py - v_matlab).^2));

fprintf('=== VALIDASI SILANG PYTHON (RK4) vs MATLAB (ode45) ===\n');
fprintf('RMSE omega_roda : %.6e rad/s\n', rmse_w);
fprintf('RMSE v_linear   : %.6e m/s\n', rmse_v);
fprintf('Max error rel.  : %.6e %%\n', max(err_rel_w));

% 5. Ekspor hasil validasi ke CSV untuk diplot oleh Gnuplot
T_out = table(t_py, w_py, w_matlab, v_py, v_matlab, err_abs_w, err_rel_w, ...
    'VariableNames', {'t', 'omega_python', 'omega_matlab', 'v_python', 'v_matlab', 'err_abs_omega', 'err_rel_persen'});
writetable(T_out, 'output_simulasi/validasi_python_vs_matlab.csv');
fprintf('File validasi tersimpan di: output_simulasi/validasi_python_vs_matlab.csv\n');
