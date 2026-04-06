"""
Tema C - Robot Explorer (nivel: avansat)
IA Lab #06 - Inteligenta Artificiala 2025-2026

Comportament de explorare autonoma care combina:
  - Wall-following (urmarire perete dreapta) - starea principala
  - Recuperare la blocaj (similar Tema A):
      * BACKWARD 1s cand e blocat
      * TURNING aleatoriu ~90 grade
  - Salvare traiectorie (X, Y) + grafic PNG la final
  - Ruleaza minim 60 de secunde fara coliziuni

Masina de stari:
  WALL_FOLLOW  -> detectat obstacol frontal -> BACKWARD
  BACKWARD     -> timp expirat             -> TURNING
  TURNING      -> timp expirat             -> WALL_FOLLOW
  WALL_FOLLOW  -> nu exista perete dreapta -> SEARCH_WALL
  SEARCH_WALL  -> perete gasit             -> WALL_FOLLOW
"""
import time
import random
from enum import Enum
from pathlib import Path
from coppeliasim_zmqremoteapi_client import RemoteAPIClient

# --- Parametri wall-following ---
V_BASE      = 2.0
TARGET_DIST = 0.4   # metri - distanta dorita fata de peretele drept
K_P         = 3.0   # coeficient proportional
FRONT_STOP  = 0.4   # metri - prag declansare recuperare
SENSOR_MAX  = 1.0

# --- Parametri recuperare ---
V_TURN    = 2.0
T_BACKWARD = 1.0
T_TURN     = 1.4    # putin mai putin de 90 grade ca sa nu se blocheze in colturi

# --- Indecsi senzori ---
RIGHT_SENSORS = [8, 9]
FRONT_SENSORS = [3, 4]


class State(Enum):
    WALL_FOLLOW  = "URMARIRE_PERETE"
    SEARCH_WALL  = "CAUTA_PERETE"
    BACKWARD     = "INAPOI"
    TURNING      = "VIRAJ"


def read_min(sim, sensors, indices):
    """Distanta minima detectata de un grup de senzori."""
    min_d = SENSOR_MAX
    for i in indices:
        result, dist, *_ = sim.readProximitySensor(sensors[i])
        if result and dist < min_d:
            min_d = dist
    return min_d


def wall_follow_velocities(dist_right):
    """Controller P pentru urmarirea peretelui din dreapta."""
    error   = dist_right - TARGET_DIST
    v_left  = V_BASE + K_P * error
    v_right = V_BASE - K_P * error
    cap = V_BASE * 1.5
    v_left  = max(-cap, min(cap, v_left))
    v_right = max(-cap, min(cap, v_right))
    return v_left, v_right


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
    print("=== Tema C: Robot Explorer ===")
    print(f"Obiectiv: explorare autonoma minim 60 secunde")
    print("(Ctrl+C pentru oprire)\n")

    state            = State.SEARCH_WALL
    state_start      = time.time()
    turn_direction   = 1
    trajectory_x     = []
    trajectory_y     = []
    start_real_time  = time.time()
    iteration        = 0

    try:
        while True:
            dist_right = read_min(sim, sensors, RIGHT_SENSORS)
            dist_front = read_min(sim, sensors, FRONT_SENSORS)
            elapsed    = time.time() - state_start
            pos        = sim.getObjectPosition(robot, sim.handle_world)
            sim_time   = sim.getSimulationTime()

            trajectory_x.append(round(pos[0], 3))
            trajectory_y.append(round(pos[1], 3))

            # --- Logica masina de stari ---
            if state == State.WALL_FOLLOW:
                if dist_front < FRONT_STOP:
                    # Obstacol frontal -> recuperare
                    state = State.BACKWARD
                    state_start = time.time()
                    turn_direction = random.choice([-1, 1])
                    dir_str = "ST" if turn_direction == 1 else "DR"
                    print(f"\n[BACKWARD] frontal={dist_front:.3f} m  viraj-urmator={dir_str}")
                    sim.setJointTargetVelocity(left_motor,  -V_BASE)
                    sim.setJointTargetVelocity(right_motor, -V_BASE)

                elif dist_right >= SENSOR_MAX * 0.95:
                    # Am pierdut peretele
                    state = State.SEARCH_WALL
                    state_start = time.time()
                    print(f"\n[CAUTA]   Perete pierdut, caut...")
                    sim.setJointTargetVelocity(left_motor,  V_BASE)
                    sim.setJointTargetVelocity(right_motor, V_BASE * 0.5)

                else:
                    v_l, v_r = wall_follow_velocities(dist_right)
                    sim.setJointTargetVelocity(left_motor,  v_l)
                    sim.setJointTargetVelocity(right_motor, v_r)
                    if iteration % 20 == 0:
                        print(f"[FOLLOW]  dr={dist_right:.3f} fr={dist_front:.3f} "
                              f"t={sim_time:.1f}s  vS={v_l:+.2f} vD={v_r:+.2f}", end='\r')

            elif state == State.SEARCH_WALL:
                if dist_front < FRONT_STOP:
                    state = State.BACKWARD
                    state_start = time.time()
                    turn_direction = random.choice([-1, 1])
                    print(f"\n[BACKWARD] obstacol in timp ce cautam peretele")
                    sim.setJointTargetVelocity(left_motor,  -V_BASE)
                    sim.setJointTargetVelocity(right_motor, -V_BASE)
                elif dist_right < SENSOR_MAX * 0.95:
                    state = State.WALL_FOLLOW
                    state_start = time.time()
                    print(f"\n[FOLLOW]  Perete gasit la {dist_right:.3f} m!")

            elif state == State.BACKWARD:
                if elapsed >= T_BACKWARD:
                    state = State.TURNING
                    state_start = time.time()
                    dir_str = "stanga" if turn_direction == 1 else "dreapta"
                    print(f"\n[TURNING] Viraj {dir_str}...")
                    sim.setJointTargetVelocity(left_motor,  -V_TURN * turn_direction)
                    sim.setJointTargetVelocity(right_motor,  V_TURN * turn_direction)

            elif state == State.TURNING:
                if elapsed >= T_TURN:
                    state = State.SEARCH_WALL
                    state_start = time.time()
                    print(f"\n[CAUTA]  Viraj complet. Caut perete...")
                    sim.setJointTargetVelocity(left_motor,  V_BASE)
                    sim.setJointTargetVelocity(right_motor, V_BASE * 0.5)

            iteration += 1
            time.sleep(0.05)

    except KeyboardInterrupt:
        real_elapsed = time.time() - start_real_time
        print(f"\n\nOprire. Timp simulare reala: {real_elapsed:.1f}s")
        if real_elapsed < 60:
            print("ATENTIE: mai putin de 60 secunde de explorare!")
        else:
            print("OK: minim 60 secunde de explorare!")

    finally:
        sim.setJointTargetVelocity(left_motor,  0.0)
        sim.setJointTargetVelocity(right_motor, 0.0)
        sim.stopSimulation()

        print(f"Puncte traiectorie inregistrate: {len(trajectory_x)}")

        # --- Grafic traiectorie ---
        try:
            import matplotlib
            matplotlib.use('Agg')
            import matplotlib.pyplot as plt
            import numpy as np

            fig, ax = plt.subplots(figsize=(8, 8))
            n = len(trajectory_x)
            colors = plt.cm.viridis(np.linspace(0, 1, n))
            for i in range(n - 1):
                ax.plot(trajectory_x[i:i+2], trajectory_y[i:i+2],
                        color=colors[i], linewidth=1.0, alpha=0.8)
            ax.plot(trajectory_x[0],  trajectory_y[0],  'go',
                    markersize=12, label='Start', zorder=5)
            ax.plot(trajectory_x[-1], trajectory_y[-1], 'rs',
                    markersize=12, label='Stop',  zorder=5)
            sm = plt.cm.ScalarMappable(cmap='viridis',
                                       norm=plt.Normalize(vmin=0, vmax=n*0.05))
            sm.set_array([])
            plt.colorbar(sm, ax=ax, label='Timp (s)')
            ax.set_xlabel('X (m)')
            ax.set_ylabel('Y (m)')
            ax.set_title('Traiectoria Robot Explorer')
            ax.legend()
            ax.set_aspect('equal')
            ax.grid(True, alpha=0.3)

            out = Path(__file__).parent / "tema_c_traiectorie.png"
            fig.savefig(out, dpi=120, bbox_inches='tight')
            plt.close(fig)
            print(f"Grafic traiectorie salvat: {out}")

        except ImportError:
            print("ATENTIE: matplotlib nu e instalat.")

        print("Simulare oprita.")


if __name__ == '__main__':
    main()
