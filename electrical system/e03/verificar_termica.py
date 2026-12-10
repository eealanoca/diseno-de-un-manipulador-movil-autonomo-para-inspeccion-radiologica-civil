"""Evaluación térmica reproducible de U1 con las curvas de catálogo."""
import json
from pathlib import Path

import matplotlib.pyplot as plt
from matplotlib.ticker import FuncFormatter
import numpy as np
from scipy.integrate import solve_ivp

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "electrical system/estudios/e03"
BASE = json.loads((ROOT / "electrical system/e02/configuracion_e02.json").read_text())
U1 = BASE["convertidor"]

# Cincon CHB500W Series Application Note V14, pp. 13 y 14.
AIR = [0.10, 0.50, 1, 1.5, 2, 2.5, 3, 3.5, 4]
SINK = [3.90, 1.74, 1.33, 1.12, 0.97, 0.92, 0.86, 0.81, 0.76]
BARE = [7.12, 6.21, 5.17, 4.29, 3.64, 2.96, 2.53, 2.37, 2.19]
AMBIENT, LIMIT, TRIP = 40.0, 95.0, 90.0
WORST_ETA, WORST_FACTOR, R_CS = 0.89, 1.15, 0.10
REDUCED_POWER, DETECTION = 85, 1.0
POWER, ETA = U1["potencia_operacion_W"], U1["eficiencia_diseno"]
CAP_CASE, CAP_SINK = U1["masa_kg"] * 800, 0.15 * 900


def loss(power, eta):
    return power * (1 / eta - 1)


def steady(airflow, eta, factor=1, ambient=AMBIENT, sink=True):
    resistance = factor * np.interp(airflow, AIR, SINK if sink else BARE)
    return ambient + loss(POWER, eta) * resistance


def transient(initial, ambient, airflow, power, eta, factor=1.0, duration=900):
    resistance = factor * np.interp(airflow, AIR, SINK) - R_CS

    def derivative(_time, temp):
        flow = (temp[0] - temp[1]) / R_CS
        return [(loss(power, eta) - flow) / CAP_CASE,
                (flow - (temp[1] - ambient) / resistance) / CAP_SINK]

    def crossing(_time, temp):
        return temp[0] - TRIP

    crossing.direction = 1
    times = np.linspace(0, duration, int(duration) + 1)
    return solve_ivp(derivative, [0, duration], initial, t_eval=times, events=crossing,
                     rtol=1e-9, atol=1e-10)


def main():
    out = OUT
    out.mkdir(parents=True, exist_ok=True)
    nominal = transient([AMBIENT, AMBIENT], AMBIENT, 2.5, POWER, ETA)
    extreme = steady(2.5, WORST_ETA, WORST_FACTOR)
    stopped = transient(nominal.y[:, -1], AMBIENT, 0.1, POWER, ETA, duration=180)
    limit_air = np.interp((LIMIT - AMBIENT) / (loss(POWER, WORST_ETA) * WORST_FACTOR),
                          SINK[::-1], AIR[::-1])
    limit_power = (TRIP - AMBIENT) / (SINK[0] * WORST_FACTOR) / (1 / WORST_ETA - 1)
    t_warning = float(stopped.t_events[0][0])
    worst_loss = loss(POWER, WORST_ETA)
    worst_initial = [extreme, extreme - R_CS*worst_loss]
    delay = transient(worst_initial, AMBIENT, .1, POWER, WORST_ETA, WORST_FACTOR, DETECTION)
    retimed = transient(delay.y[:, -1], AMBIENT, .1, REDUCED_POWER,
                        WORST_ETA, WORST_FACTOR, duration=360)
    reduced_steady = AMBIENT + loss(REDUCED_POWER, WORST_ETA) * SINK[0] * WORST_FACTOR
    hot_power = (LIMIT - 50) / (.92 * WORST_FACTOR) / (1 / WORST_ETA - 1)
    worst_runaway = transient(worst_initial, AMBIENT, .1, POWER, WORST_ETA, WORST_FACTOR, 110)
    result = {
        "fuente": U1["fuente_aplicacion"], "temperatura_ambiente_C": AMBIENT,
        "potencia_salida_W": POWER, "perdidas_nominales_W": loss(POWER, ETA),
        "perdidas_sensibilidad_W": loss(POWER, WORST_ETA),
        "sin_disipador_4ms_C": steady(4, ETA, sink=False),
        "con_disipador_2ms_nominal_C": steady(2, ETA),
        "con_disipador_2ms_sensibilidad_C": steady(2, WORST_ETA, WORST_FACTOR),
        "con_disipador_25ms_nominal_C": steady(2.5, ETA),
        "con_disipador_25ms_sensibilidad_C": extreme,
        "con_disipador_25ms_50C_sensibilidad_C": steady(2.5, WORST_ETA, WORST_FACTOR, 50),
        "velocidad_minima_sensibilidad_m_s": limit_air,
        "velocidad_diseno_m_s": 2.5, "margen_sensibilidad_K": LIMIT - extreme,
        "umbral_carcasa_C": TRIP, "tiempo_umbral_fallo_nominal_s": t_warning,
        "potencia_maxima_pasiva_a_90C_W": limit_power,
        "potencia_reducida_W": REDUCED_POWER, "retardo_fallo_s": DETECTION,
        "temperatura_pasiva_C": reduced_steady, "temperatura_pico_fallo_C": max(max(delay.y[0]), max(retimed.y[0])),
        "potencia_maxima_50C_W": hot_power,
        "capacidad_carcasa_J_K": CAP_CASE, "capacidad_disipador_J_K": CAP_SINK,
        "resistencia_interfaz_K_W": R_CS,
    }
    assert steady(4, ETA, sink=False) > 105
    assert steady(2, WORST_ETA, WORST_FACTOR) > LIMIT > extreme
    assert 2 < limit_air < 2.5 and limit_power > 90
    assert t_warning < 180 and result["temperatura_pico_fallo_C"] < LIMIT
    (out / "termica_e03.json").write_text(json.dumps(result, indent=2) + "\n")
    plt.rcParams.update({"font.family": "serif", "font.serif": ["Times New Roman", "Liberation Serif"],
                         "font.size": 10})
    fig, (left, right) = plt.subplots(1, 2, figsize=(7.8, 2.75), layout="constrained")
    velocities = np.linspace(.1, 4, 150)
    left.plot(velocities, steady(velocities, ETA), label="Nominal")
    left.plot(velocities, steady(velocities, WORST_ETA, WORST_FACTOR), label="Sensibilidad")
    left.axhline(LIMIT, color="firebrick", linestyle=":", label="Límite de diseño")
    left.axvline(2.5, color=".35", linestyle="--")
    left.set(xlabel="Velocidad en las aletas (m/s)", ylabel="Carcasa en régimen (°C)", ylim=(65, 167))
    left.legend(fontsize=8)
    right.plot(worst_runaway.t, worst_runaway.y[0], label="402 W sin ventilación")
    right.plot(np.r_[delay.t[:-1], DETECTION + retimed.t],
               np.r_[delay.y[0, :-1], retimed.y[0]], label="Reducción a 85 W tras 1 s")
    right.axhline(TRIP, color=".35", linestyle="--", label="Cota pasiva de diseño")
    right.axhline(LIMIT, color="firebrick", linestyle=":")
    right.set(xlabel="Tiempo desde la pérdida de aire (s)", ylabel="Carcasa (°C)", xlim=(0, 110))
    right.legend(fontsize=8)
    for axis in (left, right):
        axis.grid(alpha=.22)
        axis.xaxis.set_major_formatter(FuncFormatter(lambda x, _: f"{x:g}".replace(".", ",")))
        axis.yaxis.set_major_formatter(FuncFormatter(lambda y, _: f"{y:g}".replace(".", ",")))
    fig.savefig(out / "termica_e03.pdf")
    print(json.dumps(result, ensure_ascii=False))


if __name__ == "__main__":
    main()
