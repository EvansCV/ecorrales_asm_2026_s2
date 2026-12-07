"""
Simulación completa del banco didáctico de frenado.
Ejecuta 30 corridas:
  1-9: identificación simulada a 60°, 90° y 120° (3 repeticiones por ángulo)
  10-18: ajuste P, PI y PID (3 repeticiones por estrategia)
  19-30: comparación final lazo abierto vs PID, dos velocidades iniciales,
         tres repeticiones por condición.

Dependencias: numpy, pandas, matplotlib.
Todos los parámetros físicos no medidos son SUPUESTOS de simulación.
"""

from pathlib import Path
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt

OUT = Path(__file__).resolve().parent

# -------------------------
# Parámetros nominales
# -------------------------
R_DISCO = 0.080              # m
ESPESOR_MDF = 0.0055         # m; hipótesis de trabajo: 5.5 mm, no 5.5 cm
DENSIDAD_MDF = 750.0         # kg/m^3, supuesto
FACTOR_INERCIA_EXTRA = 1.10  # +10% por eje/polea/acoplamientos

M_DISCO = DENSIDAD_MDF * np.pi * R_DISCO**2 * ESPESOR_MDF
J_DISCO = 0.5 * M_DISCO * R_DISCO**2
J_EQ_NOM = FACTOR_INERCIA_EXTRA * J_DISCO

B_NOM = 2.0e-5               # N m s/rad, fricción viscosa supuesta
TAU_C_NOM = 8.0e-5           # N m, fricción seca supuesta
TAU_FRENO_MAX = 4.8e-3       # N m, torque efectivo máximo supuesto
ANGULO_CONTACTO = 68.0       # grados, zona muerta mecánica supuesta
EXPONENTE_FRENO = 1.15       # no linealidad supuesta

SERVO_TAU_NOM = 0.12         # s, constante de tiempo supuesta
SERVO_DELAY_NOM = 0.06       # s, retardo supuesto

MARCAS_POR_VUELTA = 8
T_MUESTREO = 0.15            # s, 6.67 Hz; coherente con ~145 ms/pulso a 51.62 RPM
DT = 0.002                   # s, paso interno de integración
RUIDO_SENSOR_RPM = 0.20      # desviación estándar de ruido simulada

RPM_INICIAL_1 = 51.62        # RPM, valor previamente observado
RPM_INICIAL_2 = 70.0         # RPM, segundo escenario simulado
TIEMPO_REFERENCIA = 0.90     # s, duración de la trayectoria decreciente

GANANCIAS = {
    "P":   (0.13, 0.0,    0.0),
    "PI":  (0.14, 0.0055, 0.0),
    "PID": (0.11, 0.0068, 0.01),
}
GANANCIAS_FINALES = GANANCIAS["PID"]


def simular_corrida(
    rpm_inicial=RPM_INICIAL_1,
    modo="open",
    angulo_fijo=90.0,
    ganancias=GANANCIAS_FINALES,
    semilla=1,
    tiempo_max=3.0,
    tiempo_referencia=TIEMPO_REFERENCIA,
    periodo_control=T_MUESTREO,
    paso=DT,
    feedforward=True,
    evaluar_referencia=False,
):
    """Integra la planta y registra señal óptica, servo, freno y referencia."""
    rng = np.random.default_rng(semilla)

    # Variaciones Monte Carlo entre corridas
    J_eq = J_EQ_NOM * rng.normal(1.0, 0.02)
    tau_max = TAU_FRENO_MAX * rng.normal(1.0, 0.05)
    b_eq = B_NOM * rng.normal(1.0, 0.10)
    tau_c = TAU_C_NOM * rng.normal(1.0, 0.10)
    servo_tau = SERVO_TAU_NOM * rng.normal(1.0, 0.08)
    servo_delay = max(0.0, SERVO_DELAY_NOM + rng.normal(0.0, 0.008))

    omega0 = rpm_inicial * 2.0 * np.pi / 60.0
    omega = omega0
    beta_act = 0.0
    beta_cmd = 0.0

    n = int(round(tiempo_max / paso)) + 1
    delay_steps = int(round(servo_delay / paso))
    historial_comando = np.zeros(n + delay_steps + 5)

    angulo_marca = 2.0 * np.pi / MARCAS_POR_VUELTA
    angulo_desde_marca = 0.0
    ultimo_pulso = 0.0
    ultimo_intervalo = angulo_marca / omega0
    omega_medida = omega0

    siguiente_control = 0.0
    integral = 0.0
    error_anterior = 0.0
    derivada_filtrada = 0.0
    tau_filtro_D = 0.10
    K_aw = 2.0

    filas = []

    for i in range(n):
        t = i * paso

        # Actualización del controlador
        if t + 1e-12 >= siguiente_control:
            if modo == "open":
                beta_cmd = np.clip((angulo_fijo - 60.0) / 60.0, 0.0, 1.0)

            elif modo == "pid":
                omega_ref = omega0 * max(0.0, 1.0 - t / tiempo_referencia)
                error = omega_medida - omega_ref
                kp, ki, kd = ganancias

                # Prealimentación calculada con el modelo nominal:
                # torque requerido para la pendiente de la referencia.
                if feedforward and t < tiempo_referencia:
                    aceleracion_requerida = omega0 / tiempo_referencia
                    tau_requerido = max(
                        0.0,
                        J_EQ_NOM * aceleracion_requerida
                        - B_NOM * omega_ref
                        - TAU_C_NOM,
                    )
                    fraccion_efectiva = np.clip(
                        (tau_requerido / TAU_FRENO_MAX) ** (1.0 / EXPONENTE_FRENO),
                        0.0,
                        1.0,
                    )
                    theta_ff = ANGULO_CONTACTO + (120.0 - ANGULO_CONTACTO) * fraccion_efectiva
                    beta_ff = np.clip((theta_ff - 60.0) / 60.0, 0.0, 1.0)
                else:
                    beta_ff = 0.0

                derivada_cruda = (error - error_anterior) / periodo_control
                a_filtro = tau_filtro_D / (tau_filtro_D + periodo_control)
                derivada_filtrada = (
                    a_filtro * derivada_filtrada
                    + (1.0 - a_filtro) * derivada_cruda
                )

                beta_cruda = (
                    beta_ff
                    + kp * error
                    + integral
                    + kd * derivada_filtrada
                )
                beta_saturada = float(np.clip(beta_cruda, 0.0, 1.0))

                # Anti-windup por retrocálculo
                integral += (
                    ki * periodo_control * error
                    + K_aw * periodo_control * (beta_saturada - beta_cruda)
                )
                beta_cmd = beta_saturada
                error_anterior = error

            siguiente_control += periodo_control

        historial_comando[i] = beta_cmd

        # Retardo puro aproximado del servo
        indice_retardado = i - delay_steps
        comando_retardado = (
            historial_comando[indice_retardado]
            if indice_retardado >= 0 else 0.0
        )

        # Dinámica de primer orden del servo
        beta_act += (comando_retardado - beta_act) * (paso / servo_tau)
        theta_actual = 60.0 + 60.0 * beta_act

        # Fricción de la zapata no lineal, con zona muerta
        if theta_actual > ANGULO_CONTACTO:
            x = np.clip(
                (theta_actual - ANGULO_CONTACTO)
                / (120.0 - ANGULO_CONTACTO),
                0.0,
                1.0,
            )
            tau_freno = tau_max * x**EXPONENTE_FRENO
        else:
            tau_freno = 0.0

        # Dinámica rotacional con motor desenergizado durante el frenado
        if omega > 0.0:
            alpha = -(b_eq * omega + tau_c + tau_freno) / J_eq
            omega = max(0.0, omega + alpha * paso)
        else:
            alpha = 0.0

        # Sensor óptico: ocho marcas por vuelta, actualización por evento
        angulo_desde_marca += omega * paso
        if angulo_desde_marca >= angulo_marca:
            angulo_desde_marca -= angulo_marca
            intervalo = t - ultimo_pulso
            if intervalo > 0.0:
                ultimo_intervalo = intervalo
                omega_medida = max(
                    0.0,
                    angulo_marca / intervalo
                    + rng.normal(0.0, RUIDO_SENSOR_RPM * 2.0 * np.pi / 60.0),
                )
            ultimo_pulso = t

        # Timeout dependiente del último intervalo, para no declarar cero
        # demasiado pronto cuando el disco gira lentamente.
        timeout_sensor = max(0.60, 2.2 * ultimo_intervalo)
        if t - ultimo_pulso > timeout_sensor:
            omega_medida = 0.0

        omega_ref = omega0 * max(0.0, 1.0 - t / tiempo_referencia)
        filas.append((
            t, omega, omega_medida, omega_ref,
            beta_cmd, beta_act, 60.0 + 60.0 * beta_cmd,
            theta_actual, alpha, tau_freno,
        ))

    columnas = [
        "t_s", "omega_real_rad_s", "omega_medida_rad_s", "omega_ref_rad_s",
        "beta_cmd", "beta_actual", "theta_cmd_deg", "theta_actual_deg",
        "alpha_rad_s2", "tau_freno_Nm",
    ]
    df = pd.DataFrame(filas, columns=columnas)
    df["omega_real_RPM"] = df["omega_real_rad_s"] * 60.0 / (2.0 * np.pi)
    df["omega_medida_RPM"] = df["omega_medida_rad_s"] * 60.0 / (2.0 * np.pi)
    df["omega_ref_RPM"] = df["omega_ref_rad_s"] * 60.0 / (2.0 * np.pi)
    df["error_rad_s"] = df["omega_real_rad_s"] - df["omega_ref_rad_s"]

    # Tiempo de frenado: velocidad real menor o igual a 5 RPM durante 0.1 s
    umbral = 5.0 * 2.0 * np.pi / 60.0
    debajo = df["omega_real_rad_s"].to_numpy() <= umbral
    permanencia = max(1, int(round(0.10 / paso)))
    tiempo_frenado = np.nan
    for j in range(0, len(debajo) - permanencia):
        if debajo[j:j + permanencia].all():
            tiempo_frenado = float(df["t_s"].iloc[j])
            break

    # Métricas de seguimiento solo para corridas con referencia (PID/tuning/final)
    if evaluar_referencia:
        iae = float(np.trapezoid(np.abs(df["error_rad_s"]), df["t_s"]))
        rmse = float(np.sqrt(np.mean(df["error_rad_s"]**2)))
    else:
        iae = np.nan
        rmse = np.nan

    if np.isfinite(tiempo_frenado):
        tramo_activo = df[df["t_s"] <= tiempo_frenado]
    else:
        tramo_activo = df
    saturacion_activa = float(np.mean(
        (tramo_activo["beta_cmd"] < 0.001)
        | (tramo_activo["beta_cmd"] > 0.999)
    ))

    # Pendiente promedio inicial de omega en 0.15 a 0.30 s
    tramo_alpha = df[(df["t_s"] >= 0.15) & (df["t_s"] <= 0.30)]
    if len(tramo_alpha) >= 2:
        alpha_inicial = float(np.polyfit(
            tramo_alpha["t_s"], tramo_alpha["omega_real_rad_s"], 1
        )[0])
    else:
        alpha_inicial = np.nan

    # Cruces de signo del error durante el intervalo activo (indicador simple)
    error_activo = tramo_activo["error_rad_s"].to_numpy()
    error_activo = error_activo[np.abs(error_activo) > 0.03]
    if len(error_activo) >= 2:
        cruces_error = int(np.sum(np.diff(np.sign(error_activo)) != 0))
    else:
        cruces_error = 0

    metricas = {
        "J_eq_kg_m2": J_eq,
        "tau_freno_max_Nm": tau_max,
        "b_eq_Nm_s_rad": b_eq,
        "tau_c_Nm": tau_c,
        "retardo_servo_s": servo_delay,
        "constante_servo_s": servo_tau,
        "IAE_rad_s_s": iae,
        "RMSE_rad_s": rmse,
        "tiempo_frenado_s": tiempo_frenado,
        "alpha_inicial_rad_s2": alpha_inicial,
        "saturacion_activa_pct": 100.0 * saturacion_activa,
        "angulo_maximo_deg": float(df["theta_actual_deg"].max()),
        "cruces_error": cruces_error,
    }
    return df, metricas


def agregar_corrida(lista_series, lista_resumen, sim_id, fase, estrategia,
                    rpm0, angulo, rep, semilla, modo, tiempo_max,
                    ganancias=None):
    df, m = simular_corrida(
        rpm_inicial=rpm0,
        modo=modo,
        angulo_fijo=angulo,
        ganancias=ganancias or GANANCIAS_FINALES,
        semilla=semilla,
        tiempo_max=tiempo_max,
        evaluar_referencia=(fase in ("Ajuste", "Comparacion final", "Comparación final")),
    )
    df.insert(0, "sim_id", sim_id)
    df.insert(1, "fase", fase)
    df.insert(2, "estrategia", estrategia)
    df.insert(3, "rpm_inicial", rpm0)
    df.insert(4, "angulo_fijo_deg", angulo if modo == "open" else np.nan)
    df.insert(5, "repeticion", rep)
    lista_series.append(df)

    fila = {
        "sim_id": sim_id,
        "fase": fase,
        "estrategia": estrategia,
        "rpm_inicial": rpm0,
        "angulo_fijo_deg": angulo if modo == "open" else np.nan,
        "repeticion": rep,
        "semilla": semilla,
        **m,
    }
    if ganancias:
        fila.update({
            "Kp": ganancias[0],
            "Ki": ganancias[1],
            "Kd": ganancias[2],
        })
    else:
        fila.update({"Kp": np.nan, "Ki": np.nan, "Kd": np.nan})
    lista_resumen.append(fila)
    return df, m


def main():
    series = []
    resumen = []
    sim_id = 0

    # FASE 1: 9 ensayos de identificación (3 ángulos x 3 repeticiones)
    trazas_ident = {}
    for angulo in (60.0, 90.0, 120.0):
        for rep, semilla in enumerate((11, 12, 13), start=1):
            sim_id += 1
            tmax = 18.0 if angulo == 60.0 else 3.0
            df, m = agregar_corrida(
                series, resumen, sim_id, "Identificacion",
                f"Lazo abierto {angulo:.0f} grados",
                RPM_INICIAL_1, angulo, rep, semilla, "open", tmax,
            )
            trazas_ident[(angulo, rep)] = df

    # FASE 2: 9 ensayos de ajuste (P, PI, PID; 3 repeticiones cada uno)
    trazas_tuning = {}
    for nombre, ganancias in GANANCIAS.items():
        for rep, semilla in enumerate((101, 102, 103), start=1):
            sim_id += 1
            df, m = agregar_corrida(
                series, resumen, sim_id, "Ajuste",
                nombre, RPM_INICIAL_1, np.nan, rep, semilla,
                "pid", 3.0, ganancias,
            )
            trazas_tuning[(nombre, rep)] = df

    # FASE 3: 12 ensayos finales (2 velocidades x 2 estrategias x 3 repeticiones)
    trazas_finales = {}
    for rpm0, semillas in (
        (RPM_INICIAL_1, (201, 202, 203)),
        (RPM_INICIAL_2, (301, 302, 303)),
    ):
        for estrategia in ("Lazo abierto 90 grados", "PID"):
            for rep, semilla in enumerate(semillas, start=1):
                sim_id += 1
                if estrategia.startswith("Lazo abierto"):
                    modo, angulo, gains = "open", 90.0, None
                else:
                    modo, angulo, gains = "pid", np.nan, GANANCIAS_FINALES
                df, m = agregar_corrida(
                    series, resumen, sim_id, "Comparacion final",
                    estrategia, rpm0, angulo, rep, semilla,
                    modo, 3.0, gains,
                )
                trazas_finales[(rpm0, estrategia, rep)] = df

    assert sim_id == 30, f"Se esperaban 30 simulaciones y se ejecutaron {sim_id}"

    resumen_df = pd.DataFrame(resumen)
    series_df = pd.concat(series, ignore_index=True)
    resumen_df.to_csv(OUT / "resumen_30_simulaciones.csv", index=False)
    series_df.to_csv(OUT / "series_temporales_30_simulaciones.csv", index=False)

    # Gráfica 1: identificación 60°, 90°, 120° (promedio de tres repeticiones)
    plt.figure(figsize=(9, 5))
    for angulo in (60.0, 90.0, 120.0):
        grid = np.arange(0.0, 13.0, DT)
        curves = []
        for rep in (1, 2, 3):
            tr = trazas_ident[(angulo, rep)]
            curves.append(np.interp(grid, tr["t_s"], tr["omega_real_RPM"]))
        plt.plot(grid, np.mean(curves, axis=0), label=f"{angulo:.0f}°")
    plt.xlabel("Tiempo (s)")
    plt.ylabel("Velocidad angular (RPM)")
    plt.title("Identificación simulada: efecto de la posición del freno")
    plt.grid(True)
    plt.legend()
    plt.tight_layout()
    plt.savefig(OUT / "01_identificacion_60_90_120.png", dpi=180)
    plt.close()

    # Gráfica 2: ajuste P, PI, PID y referencia
    plt.figure(figsize=(9, 5))
    for nombre in ("P", "PI", "PID"):
        tr = trazas_tuning[(nombre, 1)]
        plt.plot(tr["t_s"], tr["omega_real_RPM"], label=nombre)
    tr0 = trazas_tuning[("PID", 1)]
    plt.plot(tr0["t_s"], tr0["omega_ref_RPM"], linestyle="--", label="Referencia")
    plt.xlim(0, 1.6)
    plt.xlabel("Tiempo (s)")
    plt.ylabel("Velocidad angular (RPM)")
    plt.title("Ajuste simulado de P, PI y PID")
    plt.grid(True)
    plt.legend()
    plt.tight_layout()
    plt.savefig(OUT / "02_ajuste_P_PI_PID.png", dpi=180)
    plt.close()

    # Gráficas 3 y 4: comparación final por velocidad inicial
    for rpm0, filename in (
        (RPM_INICIAL_1, "03_comparacion_final_51_62_RPM.png"),
        (RPM_INICIAL_2, "04_comparacion_final_70_RPM.png"),
    ):
        plt.figure(figsize=(9, 5))
        for estrategia in ("Lazo abierto 90 grados", "PID"):
            grid = np.arange(0.0, 3.0 + DT, DT)
            curves = []
            for rep in (1, 2, 3):
                tr = trazas_finales[(rpm0, estrategia, rep)]
                curves.append(np.interp(grid, tr["t_s"], tr["omega_real_RPM"]))
            plt.plot(grid, np.mean(curves, axis=0), label=estrategia)
        ref = rpm0 * np.maximum(0.0, 1.0 - np.arange(0.0, 3.0 + DT, DT) / TIEMPO_REFERENCIA)
        plt.plot(np.arange(0.0, 3.0 + DT, DT), ref, linestyle="--", label="Referencia")
        plt.xlim(0, 1.8)
        plt.xlabel("Tiempo (s)")
        plt.ylabel("Velocidad angular (RPM)")
        plt.title(f"Comparación final: velocidad inicial {rpm0:.2f} RPM")
        plt.grid(True)
        plt.legend()
        plt.tight_layout()
        plt.savefig(OUT / filename, dpi=180)
        plt.close()

    # Tabla agregada de la comparación final
    final = resumen_df[resumen_df["fase"] == "Comparacion final"]
    tabla = final.groupby(["rpm_inicial", "estrategia"]).agg(
        IAE_medio=("IAE_rad_s_s", "mean"),
        IAE_desv=("IAE_rad_s_s", "std"),
        RMSE_medio=("RMSE_rad_s", "mean"),
        tiempo_frenado_medio_s=("tiempo_frenado_s", "mean"),
        saturacion_activa_pct=("saturacion_activa_pct", "mean"),
        angulo_maximo_medio_deg=("angulo_maximo_deg", "mean"),
    ).reset_index()
    tabla.to_csv(OUT / "tabla_comparacion_final.csv", index=False)

    print(f"Simulaciones ejecutadas: {sim_id}")
    print(f"Masa estimada del disco (hipótesis 5.5 mm): {M_DISCO:.6f} kg")
    print(f"Inercia del disco: {J_DISCO:.9f} kg m^2")
    print(f"Inercia equivalente nominal: {J_EQ_NOM:.9f} kg m^2")
    print("Archivos generados en:", OUT)


if __name__ == "__main__":
    main()
