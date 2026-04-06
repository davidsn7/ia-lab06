"""
Tema B - Braitenberg cu inregistrare de date (nivel: mediu-avansat)
IA Lab #06 - Inteligenta Artificiala 2025-2026

Extinde cerinta 3.5 (vehicul Braitenberg tip 'Frica') cu:
  - Logging la fiecare iteratie intr-un fisier CSV:
    timestamp, v_left, v_right, s0..s7, pos_x, pos_y
  - La final (Ctrl+C), se genereaza automat 3 grafice PNG:
    1. Traiectoria robotului in planul XY
    2. Vitezele v_left si v_right in functie de timp
    3. Heatmap al activarii senzorilor s0-s7 in timp
"""
import time
import csv
from pathlib import Path
from coppeliasim_zmqremoteapi_client import RemoteAPIClient

# --- Parametri Braitenberg (identici cu cerinta 3.5) ---
V_BASE     = 3.0
V_MAX      = 6.0
K_SENSOR   = 6.0
SENSOR_MAX = 1.0

WEIGHTS = [
    (+0.5, -0.5),
    (+1.0, -1.0),
    (+1.5, -1.5),
    (+2.0, -2.0),
    (-2.0, +2.0),
    (-1.5, +1.5),
    (-1.0, +1.0),
    (-0.5, +0.5),
]

CSV_PATH = Path(__file__).parent / "log_braitenberg.csv"
CSV_HEADER = ["timestamp", "v_left", "v_right",
              "s0", "s1", "s2", "s3", "s4", "s5", "s6", "s7",
              "pos_x", "pos_y"]


def braitenberg_step(sim, sensors):
    """
    Calculeaza vitezele Braitenberg si returneaza si lecturile normalizate
    ale celor 8 senzori frontali.

    Returns:
        (v_left, v_right, sensor_values[0..7])
    """
    v_left  = V_BASE
    v_right = V_BASE
    sensor_values = []

    for i, (w_l, w_r) in enumerate(WEIGHTS):
        result, distance, *_ = sim.readProximitySensor(sensors[i])
        if result:
            proximity = max(0.0, min(1.0, 1.0 - (distance / SENSOR_MAX)))
        else:
            proximity = 0.0
        sensor_values.append(round(proximity, 4))
        v_left  += K_SENSOR * w_l * proximity
        v_right += K_SENSOR * w_r * proximity

    v_left  = max(-V_MAX, min(V_MAX, v_left))
    v_right = max(-V_MAX, min(V_MAX, v_right))

    return v_left, v_right, sensor_values


def main():
    client = RemoteAPIClient()
    sim = client.require('sim')

    robot       = sim.getObject('/PioneerP3DX')
    left_motor  = sim.getObject('/PioneerP3DX/leftMotor')
    right_motor = sim.getObject('/PioneerP3DX/rightMotor')
    sensors     = [
        sim.getObject(f'/PioneerP3DX/ultrasonicSensor[{i}]')
        for i in range(16)
    ]

    sim.startSimulation()
    print("=== Tema B: Braitenberg cu logging ===")
    print(f"Date salvate in: {CSV_PATH}")
    print("(Ctrl+C pentru oprire si generare grafice)\n")

    rows = []
    iteration = 0

    try:
        while True:
            v_left, v_right, sensor_vals = braitenberg_step(sim, sensors)

            sim.setJointTargetVelocity(left_motor,  v_left)
            sim.setJointTargetVelocity(right_motor, v_right)

            pos = sim.getObjectPosition(robot, sim.handle_world)
            t   = sim.getSimulationTime()

            row = [round(t, 3), round(v_left, 4), round(v_right, 4),
                   *sensor_vals,
                   round(pos[0], 4), round(pos[1], 4)]
            rows.append(row)

            if iteration % 20 == 0:
                print(f"t={t:.1f}s  vS={v_left:+.2f}  vD={v_right:+.2f}  "
                      f"pos=({pos[0]:.2f}, {pos[1]:.2f})")

            iteration += 1
            time.sleep(0.05)

    except KeyboardInterrupt:
        print(f"\n\nDate colectate: {len(rows)} randuri. Salvez CSV...")

    finally:
        sim.setJointTargetVelocity(left_motor,  0.0)
        sim.setJointTargetVelocity(right_motor, 0.0)
        sim.stopSimulation()

        # --- Scriere CSV ---
        with open(CSV_PATH, "w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(CSV_HEADER)
            writer.writerows(rows)
        print(f"CSV salvat: {CSV_PATH} ({len(rows)} randuri)")

        # --- Generare grafice ---
        try:
            import matplotlib
            matplotlib.use('Agg')
            import matplotlib.pyplot as plt
            import numpy as np

            timestamps = [r[0] for r in rows]
            v_lefts    = [r[1] for r in rows]
            v_rights   = [r[2] for r in rows]
            sensor_mat = np.array([[r[3+i] for i in range(8)] for r in rows]).T
            pos_x      = [r[11] for r in rows]
            pos_y      = [r[12] for r in rows]

            output_dir = Path(__file__).parent

            # Grafic 1: Traiectoria XY
            fig, ax = plt.subplots(figsize=(7, 7))
            sc = ax.scatter(pos_x, pos_y,
                            c=np.linspace(0, 1, len(pos_x)),
                            cmap='plasma', s=4, alpha=0.7)
            ax.plot(pos_x[0],  pos_y[0],  'go', markersize=10, label='Start', zorder=5)
            ax.plot(pos_x[-1], pos_y[-1], 'rs', markersize=10, label='Stop',  zorder=5)
            plt.colorbar(sc, ax=ax, label='Timp (normalizat)')
            ax.set_xlabel('X (m)')
            ax.set_ylabel('Y (m)')
            ax.set_title('Traiectoria robotului in planul XY')
            ax.legend()
            ax.set_aspect('equal')
            ax.grid(True, alpha=0.3)
            path1 = output_dir / "grafic_1_traiectorie.png"
            fig.savefig(path1, dpi=120, bbox_inches='tight')
            plt.close(fig)
            print(f"Grafic 1 salvat: {path1}")

            # Grafic 2: Viteze in functie de timp
            fig, ax = plt.subplots(figsize=(10, 4))
            ax.plot(timestamps, v_lefts,  label='v_left',  linewidth=1.2, alpha=0.85)
            ax.plot(timestamps, v_rights, label='v_right', linewidth=1.2, alpha=0.85)
            ax.axhline(0, color='gray', linewidth=0.6, linestyle='--')
            ax.set_xlabel('Timp (s)')
            ax.set_ylabel('Viteza (rad/s)')
            ax.set_title('Vitezele motoarelor in timp')
            ax.legend()
            ax.grid(True, alpha=0.3)
            path2 = output_dir / "grafic_2_viteze.png"
            fig.savefig(path2, dpi=120, bbox_inches='tight')
            plt.close(fig)
            print(f"Grafic 2 salvat: {path2}")

            # Grafic 3: Heatmap senzori
            fig, ax = plt.subplots(figsize=(12, 4))
            im = ax.imshow(sensor_mat, aspect='auto', origin='lower',
                           cmap='hot', vmin=0, vmax=1,
                           extent=[timestamps[0], timestamps[-1], -0.5, 7.5])
            plt.colorbar(im, ax=ax, label='Proximitate (0=liber, 1=obstacol)')
            ax.set_xlabel('Timp (s)')
            ax.set_ylabel('Senzor')
            ax.set_yticks(range(8))
            ax.set_yticklabels([f'S{i}' for i in range(8)])
            ax.set_title('Heatmap activare senzori frontali (S0-S7) in timp')
            path3 = output_dir / "grafic_3_heatmap_senzori.png"
            fig.savefig(path3, dpi=120, bbox_inches='tight')
            plt.close(fig)
            print(f"Grafic 3 salvat: {path3}")

            print("\nToate graficele generate cu succes!")

        except ImportError:
            print("ATENTIE: matplotlib nu e instalat. Ruleaza: pip install matplotlib")

        print("Simulare oprita.")


if __name__ == '__main__':
    main()
