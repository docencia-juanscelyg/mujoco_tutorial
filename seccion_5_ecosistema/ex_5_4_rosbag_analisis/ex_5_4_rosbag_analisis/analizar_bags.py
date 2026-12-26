"""Ejemplo 5.4 — Compara dos bags (simulación y robot "real") con rosbag2_py.

    ros2 run ex_5_4_rosbag_analisis analizar_bags <bag_sim> <bag_real> [--figura f.png]

1. Lee /joint_states y /comando de cada bag (rosbag2_py.SequentialReader +
   rclpy.serialization.deserialize_message), con los sellos de las cabeceras.
2. Remuestrea todo en una rejilla común de 100 Hz (np.interp).
3. Por articulación calcula:
     - RMSE sim–real tal cual;
     - retardo del real respecto a la sim (correlación cruzada de derivadas);
     - RMSE tras compensar ese retardo: lo que queda es diferencia de modelo;
     - ruido de medida del real, en el tramo en reposo de 1 a 2 s;
     - error de seguimiento del comando en cada una.
4. Opcionalmente guarda una figura con las tres señales y el error.
Sale con 0 si ha podido leer las dos bags.
"""
import argparse
import sys

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

from ex_5_4_rosbag_analisis import analisis as an

DT = 0.01                    # rejilla común (s)


def leer_bag(ruta: str, topics=("/joint_states", "/comando")) -> dict:
    """{topic: (t [n], posiciones [n, 2])} a partir de los JointState de la bag."""
    lector = rosbag2_py.SequentialReader()
    # storage_id vacío: rosbag2 detecta el formato (mcap por defecto en Rolling).
    lector.open(rosbag2_py.StorageOptions(uri=ruta, storage_id=""),
                rosbag2_py.ConverterOptions("", ""))
    tipos = {t.name: t.type for t in lector.get_all_topics_and_types()}
    lector.set_filter(rosbag2_py.StorageFilter(topics=list(topics)))
    datos = {t: ([], []) for t in topics}
    while lector.has_next():
        # read_next_ext() → (topic, bytes CDR, sello de recepción, sello de envío).
        # Sustituye a read_next(), eliminado en rosbag2 0.36 (Rolling, dic. 2026).
        topic, crudo, _t_recepcion, _t_envio = lector.read_next_ext()
        msg = deserialize_message(crudo, get_message(tipos[topic]))
        # El sello de la cabecera es tiempo SIMULADO (desde 0); el de grabación,
        # tiempo de pared: para comparar dos ejecuciones se usa el primero.
        datos[topic][0].append(msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)
        datos[topic][1].append(list(msg.position))
    return {t: (np.array(ts), np.array(xs)) for t, (ts, xs) in datos.items()}


def comparar(sim: dict, real: dict) -> dict:
    """Métricas por articulación (ver docstring del módulo)."""
    t_fin = min(sim["/joint_states"][0][-1], real["/joint_states"][0][-1])
    rejilla = np.arange(0.1, t_fin, DT)
    resultado = {}
    for j, nombre in enumerate(("hombro", "codo")):
        qs = an.remuestrear(*_columna(sim["/joint_states"], j), rejilla)
        qr = an.remuestrear(*_columna(real["/joint_states"], j), rejilla)
        cmd = an.remuestrear(*_columna(sim["/comando"], j), rejilla)
        ret = an.retardo(qs, qr, DT, max_retardo=0.2)
        reposo = (rejilla >= 1.0) & (rejilla < 2.0)
        resultado[nombre] = {
            "rmse": an.rmse(qs, qr),
            "retardo": ret,
            "rmse_compensado": an.rmse(qs, an.desplazar(qr, ret, DT)),
            "ruido": an.ruido(qr[reposo]),
            "seguimiento_sim": an.rmse(cmd, qs),
            "seguimiento_real": an.rmse(cmd, qr),
            "_series": (rejilla, cmd, qs, qr),
        }
    return resultado


def _columna(serie, j):
    t, x = serie
    return t, x[:, j]


def figura(resultado: dict, ruta: str) -> None:
    import matplotlib
    matplotlib.use("Agg")                     # sin pantalla
    import matplotlib.pyplot as plt
    fig, ejes = plt.subplots(2, 2, figsize=(11, 6), sharex=True,
                             gridspec_kw={"height_ratios": [3, 1]})
    for c, (nombre, r) in enumerate(resultado.items()):
        t, cmd, qs, qr = r["_series"]
        ejes[0, c].plot(t, cmd, "k--", lw=1, label="comando")
        ejes[0, c].plot(t, qs, lw=1.5, label="sim")
        ejes[0, c].plot(t, qr, lw=1, alpha=0.8, label="real")
        ejes[0, c].set_title(f"{nombre}: retardo {r['retardo'] * 1000:.0f} ms, "
                             f"RMSE {r['rmse'] * 1000:.1f} → {r['rmse_compensado'] * 1000:.1f} mrad")
        ejes[0, c].set_ylabel("rad")
        ejes[0, c].legend(loc="upper right", fontsize=8)
        ejes[1, c].plot(t, (qr - qs) * 1000, lw=1, color="tab:red")
        ejes[1, c].set_ylabel("real − sim (mrad)")
        ejes[1, c].set_xlabel("t (s)")
    fig.tight_layout()
    fig.savefig(ruta, dpi=90)


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("bag_sim")
    p.add_argument("bag_real")
    p.add_argument("--figura", help="PNG con las señales y el error")
    args = p.parse_args(argv)
    sim, real = leer_bag(args.bag_sim), leer_bag(args.bag_real)
    for nombre, bag in (("sim", sim), ("real", real)):
        t = bag["/joint_states"][0]
        print(f"{nombre:4s}: {len(t)} joint_states, {len(bag['/comando'][0])} comandos, "
              f"{t[0]:.2f}–{t[-1]:.2f} s ({(len(t) - 1) / (t[-1] - t[0]):.1f} Hz)")
    resultado = comparar(sim, real)
    print(f"{'':8s}{'RMSE':>10s}{'retardo':>10s}{'RMSE comp.':>12s}{'ruido':>10s}"
          f"{'seg. sim':>10s}{'seg. real':>11s}")
    for nombre, r in resultado.items():
        print(f"{nombre:8s}{r['rmse'] * 1000:8.1f}mr{r['retardo'] * 1000:8.0f}ms"
              f"{r['rmse_compensado'] * 1000:10.1f}mr{r['ruido'] * 1000:8.2f}mr"
              f"{r['seguimiento_sim'] * 1000:8.1f}mr{r['seguimiento_real'] * 1000:9.1f}mr")
    if args.figura:
        figura(resultado, args.figura)
        print(f"figura: {args.figura}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
