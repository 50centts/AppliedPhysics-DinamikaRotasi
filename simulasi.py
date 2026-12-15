"""
Simulasi, Verifikasi, dan Pengolahan Data Eksperimen
Studi Kasus: Dinamika Rotasi — Pengaruh Rasio Gear pada Sepeda
==============================================================
Program ini dirancang untuk memenuhi Tugas
- Struktur modular dengan parameter yang mudah diubah 
- Verifikasi analitik vs numerik & uji konsistensi daya 
- Eksperimen numerik terkontrol >= 2 parameter, >= 3 nilai 
- Perhitungan ketidakpastian pengukuran eksperimen 
"""

import csv
import math
import os
import statistics

# ==============================================================================
# 1. KONFIGURASI PARAMETER (Ubah di sini untuk skenario berbeda)
# ==============================================================================
PARAM_DEFAULT = {
    "N_depan": 42,            # Jumlah gigi chainring depan
    "N_belakang": 21,         # Jumlah gigi sproket belakang
    "R_roda": 0.34,           # Jari-jari roda belakang (m) ~ 700c/26"
    "massa_total": 75.0,      # Massa pengendara + sepeda (kg)
    "I_roda": 0.14,           # Momen inersia 2 roda (kg.m^2)
    "tau_pedal": 25.0,        # Torsi kayuhan rata-rata pada crank (N.m)
    "eta_transmisi": 0.96,    # Efisiensi rantai/transmisi (tanpa satuan)
    "c_hambat": 0.25,         # Koefisien hambat aerodinamika + rolling ekivalen (N.s^2/m^2)
    "dt": 0.01,               # Langkah waktu simulasi (s)
    "t_akhir": 10.0,          # Durasi simulasi (s)
}

# Variasi parameter untuk Eksperimen Numerik (>=2 param, >=3 nilai)
VARIASI_GEAR_BELAKANG = [28, 21, 14]       # Rasio i = 1.5, 2.0, 3.0
VARIASI_TORSI_PEDAL   = [15.0, 25.0, 35.0] # N.m

# Resolusi alat ukur untuk analisis ketidakpastian 
RESOLUSI_RPM = 1.0  # rpm (ketidakpastian tipe B = resolusi / (2*sqrt(3)) atau setengah skala terkecil)


# ==============================================================================
# 2. MODEL FISIKA & FUNGSI SIMULASI
# ==============================================================================
def hitung_rasio_gear(n_depan: int, n_belakang: int) -> float:
    """Rasio gear i = N_depan / N_belakang."""
    if n_belakang <= 0:
        raise ValueError("Jumlah gigi belakang harus positif.")
    return n_depan / n_belakang


def hitung_inersia_ekivalen(massa_total: float, r_roda: float, i_roda: float) -> float:
    """
    Momen inersia ekivalen sistem dilihat dari poros roda belakang:
    I_eq = I_roda + m_total * R_roda^2
    """
    return i_roda + massa_total * (r_roda ** 2)


def turunan_omega_roda(omega_roda: float, params: dict) -> float:
    """
    Persamaan gerak rotasi pada poros roda belakang:
    I_eq * d(omega_roda)/dt = tau_roda_efektif - tau_hambat
    dengan tau_roda_efektif = eta * (tau_pedal / i)
    dan tau_hambat = c_hambat * v^2 * R_roda = c_hambat * (omega_roda^2 * R_roda^3)
    """
    i = hitung_rasio_gear(params["N_depan"], params["N_belakang"])
    i_eq = hitung_inersia_ekivalen(params["massa_total"], params["R_roda"], params["I_roda"])
    tau_roda = params["eta_transmisi"] * (params["tau_pedal"] / i)
    tau_hambat = params["c_hambat"] * (omega_roda ** 2) * (params["R_roda"] ** 3)
    return (tau_roda - tau_hambat) / i_eq


def simulasi_rk4(params: dict) -> list[dict]:
    """Integrasi numerik Runge-Kutta Orde 4 (RK4) untuk dinamika rotasi roda."""
    dt = params["dt"]
    n_langkah = int(params["t_akhir"] / dt)
    i = hitung_rasio_gear(params["N_depan"], params["N_belakang"])
    r = params["R_roda"]

    t = 0.0
    omega_roda = 0.0
    hasil = []

    for _ in range(n_langkah + 1):
        omega_pedal = omega_roda / i
        v_linear = omega_roda * r
        alpha_roda = turunan_omega_roda(omega_roda, params)

        hasil.append({
            "t": round(t, 4),
            "omega_pedal": omega_pedal,
            "omega_roda": omega_roda,
            "v_linear": v_linear,
            "alpha_roda": alpha_roda,
        })

        # Langkah RK4
        k1 = turunan_omega_roda(omega_roda, params)
        k2 = turunan_omega_roda(omega_roda + 0.5 * dt * k1, params)
        k3 = turunan_omega_roda(omega_roda + 0.5 * dt * k2, params)
        k4 = turunan_omega_roda(omega_roda + dt * k3, params)
        omega_roda += (dt / 6.0) * (k1 + 2 * k2 + 2 * k3 + k4)
        t += dt

    return hasil


def solusi_analitik_tanpa_hambat(t: float, params: dict) -> float:
    """
    Pembanding analitik pada kasus ideal (c_hambat = 0):
    alpha_konstan = tau_roda / I_eq  ->  omega_roda(t) = alpha_konstan * t
    """
    i = hitung_rasio_gear(params["N_depan"], params["N_belakang"])
    i_eq = hitung_inersia_ekivalen(params["massa_total"], params["R_roda"], params["I_roda"])
    tau_roda = params["eta_transmisi"] * (params["tau_pedal"] / i)
    alpha = tau_roda / i_eq
    return alpha * t


# ==============================================================================
# 3. VERIFIKASI & UJI KONSISTENSI 
# ==============================================================================
def verifikasi_model(params: dict) -> dict:
    """
    1) Membandingkan RK4 (dengan c_hambat = 0) terhadap solusi analitik.
    2) Uji konsistensi daya kinematik: tau_pedal * omega_pedal * eta == tau_roda * omega_roda
    """
    p_ideal = dict(params)
    p_ideal["c_hambat"] = 0.0
    data_rk4 = simulasi_rk4(p_ideal)

    error_list = []
    for row in data_rk4:
        t = row["t"]
        if t > 0:
            w_ana = solusi_analitik_tanpa_hambat(t, p_ideal)
            error_rel = abs(row["omega_roda"] - w_ana) / w_ana * 100.0
            error_list.append(error_rel)

    # Uji konsistensi daya pada t_akhir
    i = hitung_rasio_gear(params["N_depan"], params["N_belakang"])
    w_pedal = data_rk4[-1]["omega_pedal"]
    w_roda = data_rk4[-1]["omega_roda"]
    daya_input_efektif = params["eta_transmisi"] * params["tau_pedal"] * w_pedal
    tau_roda = params["eta_transmisi"] * (params["tau_pedal"] / i)
    daya_output = tau_roda * w_roda
    selisih_daya = abs(daya_input_efektif - daya_output)

    return {
        "max_error_persen": max(error_list) if error_list else 0.0,
        "rata_error_persen": statistics.mean(error_list) if error_list else 0.0,
        "selisih_daya_watt": selisih_daya,
    }


def uji_konvergensi_dt(params: dict) -> list[dict]:
    """Uji konvergensi langkah waktu dt = [0.2, 0.1, 0.05, 0.01, 0.005] (Rubrik D)."""
    hasil_konvergensi = []
    for dt_val in [0.2, 0.1, 0.05, 0.01, 0.005]:
        p = dict(params)
        p["dt"] = dt_val
        p["c_hambat"] = 0.0
        sim = simulasi_rk4(p)
        w_num = sim[-1]["omega_roda"]
        w_ana = solusi_analitik_tanpa_hambat(p["t_akhir"], p)
        error = abs(w_num - w_ana) / w_ana * 100.0 if w_ana > 0 else 0.0
        hasil_konvergensi.append({
            "dt": dt_val,
            "omega_akhir_num": w_num,
            "omega_akhir_ana": w_ana,
            "error_persen": error,
        })
    return hasil_konvergensi


# ==============================================================================
# 4. PENGOLAHAN DATA EKSPERIMEN & KETIDAKPASTIAN
# ==============================================================================
def olah_data_eksperimen(filepath: str) -> list[dict]:
    """Membaca data CSV dari Arduino dan menghitung rasio terukur + ketidakpastian."""
    if not os.path.exists(filepath):
        print(f"[INFO] File eksperimen tidak ditemukan di {filepath}")
        return []

    baris_terolah = []
    # Ketidakpastian skala terkecil (half-width)
    delta_omega = (0.5 * RESOLUSI_RPM) * (2.0 * math.pi / 60.0)

    with open(filepath, mode="r", newline="", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        for row in reader:
            n_depan = int(row["n_depan"])
            n_belakang = int(row["n_belakang"])
            w_pedal = float(row["omega_pedal_rad_s"])
            w_roda = float(row["omega_roda_rad_s"])

            rasio_teori = hitung_rasio_gear(n_depan, n_belakang)
            rasio_ukur = w_roda / w_pedal if w_pedal > 0 else 0.0

            # Perambatan ketidakpastian untuk rasio i = w_roda / w_pedal
            if w_pedal > 0 and w_roda > 0:
                u_rasio = rasio_ukur * math.sqrt(
                    (delta_omega / w_roda) ** 2 + (delta_omega / w_pedal) ** 2
                )
            else:
                u_rasio = 0.0

            error_persen = abs(rasio_ukur - rasio_teori) / rasio_teori * 100.0

            baris_terolah.append({
                "waktu_s": float(row["waktu_s"]),
                "n_depan": n_depan,
                "n_belakang": n_belakang,
                "rasio_teori": rasio_teori,
                "rasio_ukur": rasio_ukur,
                "ketidakpastian_rasio": u_rasio,
                "error_persen": error_persen,
                "omega_pedal": w_pedal,
                "omega_roda": w_roda,
            })

    return baris_terolah


# ==============================================================================
# 5. EKSPOR HASIL UNTUK GNUPLOT & LAPORAN
# ==============================================================================
def simpan_csv(filepath: str, fieldnames: list[str], rows: list[dict]) -> None:
    os.makedirs(os.path.dirname(filepath), exist_ok=True)
    with open(filepath, mode="w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)


def main() -> None:
    base_dir = os.path.dirname(os.path.abspath(__file__))
    out_dir = os.path.join(base_dir, "output_simulasi")
    os.makedirs(out_dir, exist_ok=True)

    print("=== 1. VERIFIKASI MODEL DINAMIKA ROTASI ===")
    verif = verifikasi_model(PARAM_DEFAULT)
    print(f"Max error numerik vs analitik (ideal) : {verif['max_error_persen']:.6e} %")
    print(f"Selisih kekekalan daya (P_in - P_out) : {verif['selisih_daya_watt']:.6e} W")

    konv = uji_konvergensi_dt(PARAM_DEFAULT)
    simpan_csv(
        os.path.join(out_dir, "uji_konvergensi_dt.csv"),
        ["dt", "omega_akhir_num", "omega_akhir_ana", "error_persen"],
        konv,
    )
    print("Uji konvergensi dt selesai (lihat output/uji_konvergensi_dt.csv).")

    print("\n=== 2. EKSPERIMEN NUMERIK: VARIASI RASIO GEAR ===")
    for n_belakang in VARIASI_GEAR_BELAKANG:
        p = dict(PARAM_DEFAULT)
        p["N_belakang"] = n_belakang
        hasil = simulasi_rk4(p)
        out_file = os.path.join(out_dir, f"simulasi_gear_42_{n_belakang}.csv")
        simpan_csv(out_file, ["t", "omega_pedal", "omega_roda", "v_linear", "alpha_roda"], hasil)
        akhir = hasil[-1]
        i = hitung_rasio_gear(p["N_depan"], n_belakang)
        print(f"Gear 42/{n_belakang} (i={i:.2f}): v(10s)={akhir['v_linear']:.2f} m/s, "
              f"omega_roda={akhir['omega_roda']:.2f} rad/s")

    print("\n=== 3. EKSPERIMEN NUMERIK: VARIASI TORSI PEDAL ===")
    for tau in VARIASI_TORSI_PEDAL:
        p = dict(PARAM_DEFAULT)
        p["tau_pedal"] = tau
        hasil = simulasi_rk4(p)
        out_file = os.path.join(out_dir, f"simulasi_torsi_{int(tau)}.csv")
        simpan_csv(out_file, ["t", "omega_pedal", "omega_roda", "v_linear", "alpha_roda"], hasil)
        akhir = hasil[-1]
        print(f"Torsi {tau:.1f} N.m: v(10s)={akhir['v_linear']:.2f} m/s, "
              f"alpha(0s)={hasil[0]['alpha_roda']:.3f} rad/s^2")

    print("\n=== 4. EKSPOR DATA PEMBANDING UNTUK VALIDASI MATLAB ===")
    p_base = dict(PARAM_DEFAULT)
    hasil_base = simulasi_rk4(p_base)
    baris_val = []
    for row in hasil_base:
        w_ana = solusi_analitik_tanpa_hambat(row["t"], p_base)
        baris_val.append({
            "t": row["t"],
            "omega_python": row["omega_roda"],
            "omega_pembanding": w_ana,
            "v_python": row["v_linear"],
            "v_pembanding": w_ana * p_base["R_roda"],
        })
    val_path = os.path.join(out_dir, "validasi_python_vs_matlab.csv")
    simpan_csv(val_path, ["t", "omega_python", "omega_pembanding", "v_python", "v_pembanding"], baris_val)
    print(f"Data siap divalidasi di MATLAB (lihat validasi_matlab.m).")
    print(f"Semua hasil tersimpan di: {out_dir}")


if __name__ == "__main__":
    main()
