"""
Tema D - Braitenberg 'Iubire' (Bonus)
IA Lab #06 - Inteligenta Artificiala 2025-2026

Vehicul Braitenberg tip 'Iubire':
  - Conexiuni IPSILATERALE INHIBITORII:
      * Senzor stanga REDUCE viteza motor stang
      * Senzor dreapta REDUCE viteza motor drept
  - Efect emergent: robotul SE APROPIE de sursa de stimul,
    dar DECELERAZA pe masura ce se apropie si se opreste langa ea.
    Comportament similar 'atractiei magnetice' / 'iubirii'.

Comparatie cu 'Frica' (cerinta 3.5):
  'Frica'   = ipsilaterale EXCITATOARE  => roata ipsilaterala mai rapida
                                         => vireaza OPUS obstacolului (EVITARE)
  'Iubire'  = ipsilaterale INHIBITORII  => roata ipsilaterala mai lenta
                                         => vireaza SPRE obstacol (ATRACTIE + OPRIRE)

Teoria lui Braitenberg:
  Prin simpla schimbare a semnului ponderilor (excitator -> inhibitor),
  acelasi circuit senzor-motor trece de la comportament de 'frica' la
  comportament de 'iubire'. Complexitatea comportamentala emerga din
  conexiuni simple - fara stare interna, fara planificare.
"""
import time
from coppeliasim_zmqremoteapi_client import RemoteAPIClient

# --- Parametri comuni ---
V_BASE     = 3.0   # rad/s - viteza de baza
V_MAX      = 6.0   # rad/s - viteza maxima
V_MIN      = 0.0   # rad/s - viteza minima (nu merge inapoi in modul 'Iubire')
K_SENSOR   = 6.0   # factor amplificare
SENSOR_MAX = 1.0

# --- Ponderi 'Iubire': ipsilaterale INHIBITORII (semn negativ) ---
# Senzor stanga inhiba motorul stang  => roata stanga incetineste => vireaza stanga (spre obstacol)
# Senzor dreapta inhiba motorul drept => roata dreapta incetineste => vireaza dreapta (spre obstacol)
#
# Comparatie cu 'Frica' (cerinta 3.5):
#   'Frica'  S0: (+0.5, -0.5)  => stanga excitata, dreapta inhibata  => vireaza DREAPTA (departe)
#   'Iubire' S0: (-0.5, +0.5)  => stanga inhibata, dreapta excitata  => vireaza STANGA  (spre)
#
# Practic: inversam semnele din cerinta 3.5
WEIGHTS_IUBIRE = [
    (-0.5, +0.5),   # S0 fata-stanga-ext    -> inhiba stanga, excita dreapta -> vireaza stanga (spre stimul stanga)
    (-1.0, +1.0),   # S1 fata-stanga
    (-1.5, +1.5),   # S2 fata-centru-st
    (-2.0, +2.0),   # S3 fata-centru-st     -> efect maxim: vira puternic spre stimul
    (+2.0, -2.0),   # S4 fata-centru-dr     -> inhiba dreapta, excita stanga -> vireaza dreapta (spre stimul dreapta)
    (+1.5, -1.5),   # S5 fata-centru-dr
    (+1.0, -1.0),   # S6 fata-dreapta
    (+0.5, -0.5),   # S7 fata-dreapta-ext
]

# --- Ponderi 'Frica' (cerinta 3.5) - pentru comparatie ---
WEIGHTS_FRICA = [
    (+0.5, -0.5),
    (+1.0, -1.0),
    (+1.5, -1.5),
    (+2.0, -2.0),
    (-2.0, +2.0),
    (-1.5, +1.5),
    (-1.0, +1.0),
    (-0.5, +0.5),
]


def compute_velocities(sim, sensors, weights, mode_label):
    """
    Calculeaza vitezele Braitenberg folosind ponderile specificate.

    Args:
        sim: API CoppeliaSim
        sensors: lista handle-urilor senzorilor
        weights: lista de tupluri (w_stang, w_drept) pentru S0..S7
        mode_label: 'IUBIRE' sau 'FRICA' (pentru afisare)

    Returns:
        (v_left, v_right, proximity_sum)
    """
    v_left  = V_BASE
    v_right = V_BASE
    proximity_sum = 0.0

    for i, (w_l, w_r) in enumerate(weights):
        result, distance, *_ = sim.readProximitySensor(sensors[i])
        if result:
            proximity = max(0.0, min(1.0, 1.0 - (distance / SENSOR_MAX)))
            proximity_sum += proximity
            v_left  += K_SENSOR * w_l * proximity
            v_right += K_SENSOR * w_r * proximity

    if mode_label == 'IUBIRE':
        # In modul 'Iubire', cand stimulul e maxim, viteza se reduce la 0
        # (robotul se opreste langa sursa) - nu lasam viteze negative
        v_left  = max(V_MIN, min(V_MAX, v_left))
        v_right = max(V_MIN, min(V_MAX, v_right))
    else:
        v_left  = max(-V_MAX, min(V_MAX, v_left))
        v_right = max(-V_MAX, min(V_MAX, v_right))

    return v_left, v_right, proximity_sum


def main():
    client = RemoteAPIClient()
    sim = client.require('sim')

    left_motor  = sim.getObject('/PioneerP3DX/leftMotor')
    right_motor = sim.getObject('/PioneerP3DX/rightMotor')
    sensors     = [
        sim.getObject(f'/PioneerP3DX/ultrasonicSensor[{i}]')
        for i in range(16)
    ]

    print("=== Tema D: Braitenberg 'Iubire' ===")
    print()
    print("Selecteaza modul de rulare:")
    print("  1 = 'Iubire'  (ipsilaterale inhibitorii - atractie)")
    print("  2 = 'Frica'   (ipsilaterale excitatoare - evitare)")
    print()
    choice = input("Alegere [1/2, default=1]: ").strip()

    if choice == '2':
        weights = WEIGHTS_FRICA
        mode    = 'FRICA'
        desc    = "Evita obstacolele, vireaza DEPARTE de stimul"
    else:
        weights = WEIGHTS_IUBIRE
        mode    = 'IUBIRE'
        desc    = "Se apropie de obstacole, INCETINESTE langa stimul"

    print(f"\nMod: {mode} - {desc}")
    print("Plaseaza un obiect in fata robotului si observa comportamentul.")
    print("(Ctrl+C pentru oprire)\n")

    sim.startSimulation()

    try:
        iteration = 0
        while True:
            v_left, v_right, prox_sum = compute_velocities(sim, sensors, weights, mode)

            sim.setJointTargetVelocity(left_motor,  v_left)
            sim.setJointTargetVelocity(right_motor, v_right)

            if iteration % 20 == 0:
                status = ""
                if mode == 'IUBIRE':
                    if prox_sum > 0.5:
                        status = "<-- APROAPE DE STIMUL, incetinesc"
                    elif prox_sum > 0.1:
                        status = "<-- Detectez stimul, ma apropii"
                    else:
                        status = "Caut stimul..."
                else:
                    if prox_sum > 0.1:
                        status = "<-- Evit obstacol!"
                    else:
                        status = "Niciun obstacol."

                print(f"[{mode}] vS={v_left:+.2f}  vD={v_right:+.2f}  "
                      f"prox_sum={prox_sum:.3f}  {status}")

            iteration += 1
            time.sleep(0.05)

    except KeyboardInterrupt:
        print(f"\nOprire mod {mode}.")
    finally:
        sim.setJointTargetVelocity(left_motor,  0.0)
        sim.setJointTargetVelocity(right_motor, 0.0)
        sim.stopSimulation()
        print("Simulare oprita.")


if __name__ == '__main__':
    main()
