"""
Tema A - Evitare cu recuperare (nivel: mediu)
IA Lab #06 - Inteligenta Artificiala 2025-2026

Masina de stari cu 3 stari: FORWARD, BACKWARD, TURNING.
Cand robotul detecteaza un obstacol frontal:
  1. Da inapoi 1 secunda (BACKWARD)
  2. Vireaza aleatoriu stanga sau dreapta ~90 grade (TURNING)
  3. Reia mersul inainte (FORWARD)
"""
import time
import random
from enum import Enum
from coppeliasim_zmqremoteapi_client import RemoteAPIClient


# --- Parametri de comportament ---
V_FORWARD     = 2.0   # rad/s - viteza inainte
V_TURN        = 2.0   # rad/s - viteza viraj
STOP_DIST     = 0.5   # metri - prag detectare obstacol frontal
T_BACKWARD    = 1.0   # secunde - timp mers inapoi
T_TURN        = 1.57  # secunde - timp viraj ~90 grade
FRONT_SENSORS = [2, 3, 4, 5]   # senzori frontali (centru-stanga si centru-dreapta)
SENSOR_MAX    = 1.0   # metri - valoare implicita cand senzorul nu detecteaza


class RobotState(Enum):
    FORWARD  = "INAINTE"
    BACKWARD = "INAPOI"
    TURNING  = "VIRAJ"


def get_min_front_distance(sim, sensors):
    """Returneaza distanta minima detectata de senzorii frontali."""
    min_dist = SENSOR_MAX
    for idx in FRONT_SENSORS:
        result, distance, *_ = sim.readProximitySensor(sensors[idx])
        if result and distance < min_dist:
            min_dist = distance
    return min_dist


def next_state(current_state, dist_front):
    """
    Determina urmatoarea stare a masinii de stari.

    Tranzitii:
        FORWARD  + obstacol aproape => BACKWARD
        BACKWARD + timp expirat     => TURNING
        TURNING  + timp expirat     => FORWARD
        (tranzitiile bazate pe timp sunt gestionate in main())
    """
    if current_state == RobotState.FORWARD and dist_front < STOP_DIST:
        return RobotState.BACKWARD
    return current_state


def main():
    client = RemoteAPIClient()
    sim = client.require('sim')

    left_motor  = sim.getObject('/PioneerP3DX/leftMotor')
    right_motor = sim.getObject('/PioneerP3DX/rightMotor')
    sensors = [
        sim.getObject(f'/PioneerP3DX/ultrasonicSensor[{i}]')
        for i in range(16)
    ]

    sim.startSimulation()
    print("=== Tema A: Evitare cu recuperare ===")
    print("Masina de stari: FORWARD -> BACKWARD -> TURNING -> FORWARD")
    print("(Ctrl+C pentru oprire)\n")

    state = RobotState.FORWARD
    state_start_time = time.time()
    turn_direction = 1   # +1 = stanga, -1 = dreapta (ales aleatoriu la fiecare recuperare)

    try:
        while True:
            dist_front = get_min_front_distance(sim, sensors)
            elapsed = time.time() - state_start_time

            if state == RobotState.FORWARD:
                # Verificam daca trebuie sa trecem in BACKWARD
                new_state = next_state(state, dist_front)
                if new_state == RobotState.BACKWARD:
                    state = RobotState.BACKWARD
                    state_start_time = time.time()
                    turn_direction = random.choice([-1, 1])
                    dir_label = "stanga" if turn_direction == 1 else "dreapta"
                    print(f"[BACKWARD] Obstacol la {dist_front:.3f} m! Dau inapoi... (viraj urmator: {dir_label})")
                    sim.setJointTargetVelocity(left_motor,  -V_FORWARD)
                    sim.setJointTargetVelocity(right_motor, -V_FORWARD)

                else:
                    sim.setJointTargetVelocity(left_motor,  V_FORWARD)
                    sim.setJointTargetVelocity(right_motor, V_FORWARD)
                    print(f"[FORWARD]  dist_fata={dist_front:.3f} m", end='\r')

            elif state == RobotState.BACKWARD:
                # Dupa T_BACKWARD secunde, trecem la TURNING
                if elapsed >= T_BACKWARD:
                    state = RobotState.TURNING
                    state_start_time = time.time()
                    print(f"\n[TURNING]  Viraj {'stanga' if turn_direction == 1 else 'dreapta'} ~90 grade...")
                    sim.setJointTargetVelocity(left_motor,  -V_TURN * turn_direction)
                    sim.setJointTargetVelocity(right_motor,  V_TURN * turn_direction)

            elif state == RobotState.TURNING:
                # Dupa T_TURN secunde, reluam mersul inainte
                if elapsed >= T_TURN:
                    state = RobotState.FORWARD
                    state_start_time = time.time()
                    print(f"[FORWARD]  Viraj complet. Reiau mersul inainte.")
                    sim.setJointTargetVelocity(left_motor,  V_FORWARD)
                    sim.setJointTargetVelocity(right_motor, V_FORWARD)

            time.sleep(0.05)   # 20 Hz

    except KeyboardInterrupt:
        print("\n\nOprire manuala.")
    finally:
        sim.setJointTargetVelocity(left_motor,  0.0)
        sim.setJointTargetVelocity(right_motor, 0.0)
        sim.stopSimulation()
        print("Simulare oprita.")


if __name__ == '__main__':
    main()
