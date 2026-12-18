"""Exécuter un plan Coverage Core dans DroneSim et diffuser les positions vers Unity."""
import argparse
import json
import signal
import sys
from pathlib import Path

import numpy as np
import pybullet as p
from PyQt6.QtCore import QCoreApplication, QObject, Qt, QTimer
from PyQt6.QtWidgets import QApplication
from pythonosc.udp_client import SimpleUDPClient

ROOT = Path(__file__).resolve().parents[1]
CORE = ROOT.parent / "coverage_core"
PLAN = CORE / "scenarios/missions/terrain_1500m_8_drones/dronesim_plan.json"
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(CORE))

from dronesim.control.INDIControl import INDIControl
from dronesim.envs.BaseAviary import Physics
from dronesim.envs.CtrlAviary import CtrlAviary
from execution.battery_return import BatteryReturn
from execution.wp_velocity import LegFollower

OSC_IP = "127.0.0.1"
OSC_UNITY_PORT = 3001
DRONE_POSITION_ADDRESS = "/send_drone_data"
DRONE_ROUTE_ADDRESS = "/send_drone_route"  # points restants du trajet prévu
SIMULATION_FREQ = 240  # in Hz, pas de la physique PyBullet
CONTROL_FREQ = 30  # in Hz, suivi des points et commande INDI
CONTROL_RATE = round(1000 / CONTROL_FREQ)  # in ms

PAD_SPACING_METRES = 8
PAD_ALTITUDE_METRES = 0.1
TAKEOFF_SPEED = 2  # m/s, montée du pad vers le premier point
BRAKE_ACCEL = 1.0  # m/s², décélération à l'approche d'un point
ARRIVE_TOL_METRES = 1

ROUTE = "ROUTE"    # suit une route ou rejoint le point où il l'a quittée
RETURN = "RETURN"  # rentre au pad, batterie à la réserve
SWAP = "SWAP"      # au pad, changement de batterie


class MultiDroneNavAutoController(QObject):
    def __init__(self, plan, gui=False, unity_port=None):
        super().__init__()

        self.osc_client = SimpleUDPClient(OSC_IP, unity_port) if unity_port is not None else None

        self.params = plan["params"]  # vitesse de transit, écart d'altitude, batterie...
        self.routes = plan["routes"]  # routes Coverage Core, en mètres depuis le départ
        self.NB_OF_DRONES = int(self.params["drones"])
        self.pending = list(self.routes)  # routes pas encore attribuées

        self.env = None
        self.controllers = []
        self.pads = []
        self.create_flyingsim(gui)

        # --- Un état par drone ---
        self.followers = [None] * self.NB_OF_DRONES  # LegFollower en cours, None = pas de déplacement
        self.targets = [None] * self.NB_OF_DRONES  # dernier point visé, tenu en stationnaire
        self.phases = [None] * self.NB_OF_DRONES  # ROUTE, RETURN, SWAP, None = plus de route
        self.battery = BatteryReturn(self.params)  # règle de réserve de Coverage Core
        self.battery_s = [self.battery.capacity_s] * self.NB_OF_DRONES  # autonomie restante, en secondes
        self.swap_end_s = [0.0] * self.NB_OF_DRONES  # fin du changement de batterie, en temps simulé
        self.resume = [None] * self.NB_OF_DRONES  # (point quitté, segments restants) d'une route interrompue
        self.sim_time_s = 0.0
        self.sent_routes = [None] * self.NB_OF_DRONES  # (LegFollower, points restants) au dernier envoi à Unity

        for drone in range(self.NB_OF_DRONES):
            self.assign_route(drone)

        self.simulation_timer = QTimer()
        self.simulation_timer.setTimerType(Qt.TimerType.PreciseTimer)
        self.simulation_timer.timeout.connect(self.update_simulation)

        self.start_simulation()

    def send_osc(self, address, args):
        self.osc_client.send_message(address, args)

    def create_flyingsim(self, gui):
        #### Un pad par drone, alignés sur l'axe x autour du départ ####
        for drone in range(self.NB_OF_DRONES):
            x = (drone - (self.NB_OF_DRONES - 1) / 2) * PAD_SPACING_METRES
            self.pads.append([x, 0, PAD_ALTITUDE_METRES])

        self.env = CtrlAviary(
            drone_model=["robobee"] * self.NB_OF_DRONES,
            num_drones=self.NB_OF_DRONES,
            initial_xyzs=np.array(self.pads),
            initial_rpys=np.zeros((self.NB_OF_DRONES, 3)),
            initial_vels=np.zeros((self.NB_OF_DRONES, 3)),
            physics=Physics.PYB,
            freq=SIMULATION_FREQ,
            aggregate_phy_steps=SIMULATION_FREQ // CONTROL_FREQ,
            gui=gui,
            obstacles=False,
            user_debug_gui=False,
        )
        self.controllers = [INDIControl(drone_model="robobee") for _ in range(self.NB_OF_DRONES)]

        if gui:
            p.resetDebugVisualizerCamera(1800, 0, -70, [0, 0, 0], self.env.CLIENT)
            for route in self.routes:
                for start, end in zip(route, route[1:]):
                    p.addUserDebugLine(start[:3], end[:3], [0, 0.5, 1], physicsClientId=self.env.CLIENT)

    # ROUTES ET BATTERIE
    def assign_route(self, drone):
        """Au lancement et après un changement de batterie : prendre la prochaine route."""
        if not self.pending:
            self.followers[drone] = None
            self.phases[drone] = None
            return
        route = self.pending.pop(0)
        altitude_offset = drone * self.params.get("alt_sep", 1)
        position = self.env.pos[drone]
        legs = [((position[0], position[1], route[0][2] + altitude_offset), TAKEOFF_SPEED)]
        speed = self.params["xfer_speed"]
        for index, point in enumerate(route):
            x, y, z, next_speed = point
            if index == len(route) - 1:
                x, y = self.pads[drone][:2]  # le dernier point de la route est la pose au pad
            else:
                z += altitude_offset
            legs.append(((x, y, z), speed))
            speed = next_speed
        self.followers[drone] = LegFollower(legs, arrive_tol=ARRIVE_TOL_METRES)
        self.phases[drone] = ROUTE
        print(f"Drone {drone + 1} : nouvelle route ({len(route)} points)", flush=True)

    def start_return(self, drone, position):
        """Batterie à la réserve : garder la fin de la route et rentrer au pad."""
        self.resume[drone] = (tuple(position), list(self.followers[drone].legs))
        altitude_offset = drone * self.params.get("alt_sep", 1)
        x, y, _ = self.pads[drone]
        landing = (x, y, self.params["land_altitude"])
        legs = self.battery.legs_between(position, landing, altitude_offset)
        self.followers[drone] = LegFollower(legs, arrive_tol=ARRIVE_TOL_METRES)
        self.phases[drone] = RETURN
        print(f"Drone {drone + 1} : réserve batterie ({self.battery_s[drone]:.0f} s), retour au pad", flush=True)

    def start_swap(self, drone):
        """Au pad : changer la batterie pendant swap_s secondes."""
        self.followers[drone] = None
        self.phases[drone] = SWAP
        self.swap_end_s[drone] = self.sim_time_s + self.battery.swap_s
        print(f"Drone {drone + 1} : changement de batterie", flush=True)

    def finish_swap(self, drone):
        """Batterie pleine : reprendre la route interrompue, sinon prendre la suivante."""
        self.battery_s[drone] = self.battery.capacity_s
        if self.resume[drone] is None:
            self.assign_route(drone)
            return
        point, remaining_legs = self.resume[drone]
        self.resume[drone] = None
        altitude_offset = drone * self.params.get("alt_sep", 1)
        legs = self.battery.legs_between(self.env.pos[drone], point, altitude_offset)
        self.followers[drone] = LegFollower(legs + remaining_legs, arrive_tol=ARRIVE_TOL_METRES)
        self.phases[drone] = ROUTE
        print(f"Drone {drone + 1} : retour au point quitté", flush=True)

    def update_battery(self, drone, position):
        if self.phases[drone] == SWAP:
            if self.sim_time_s >= self.swap_end_s[drone]:
                self.finish_swap(drone)
            return
        if self.phases[drone] is None:
            return
        self.battery_s[drone] -= 1 / CONTROL_FREQ
        if self.phases[drone] == ROUTE and \
                self.battery.must_return(self.battery_s[drone], position, self.pads[drone]):
            self.start_return(drone, position)

    # SIMULATION
    def compute_target(self, drone, position):
        """Point visé et vitesse de consigne du drone pour ce pas."""
        follower = self.followers[drone]
        if follower is not None:
            command = follower.step(position)
            if command is None:
                self.targets[drone] = position.copy()
                self.start_swap(drone)  # fin de route ou retour terminé : le drone est au pad
            else:
                self.targets[drone] = np.array(follower.target)
                distance = np.linalg.norm(self.targets[drone] - position)
                # Ralentir à l'approche du point : v² ≤ 2·a·d, et pas plus vite que la distance par seconde.
                speed = min(np.linalg.norm(command), np.sqrt(2 * BRAKE_ACCEL * distance), distance)
                velocity = np.array(command) * speed / np.linalg.norm(command)
                return position, velocity
        if self.targets[drone] is None:
            self.targets[drone] = position.copy()
        return self.targets[drone], np.zeros(3)  # stationnaire sur le dernier point visé

    def update_simulation(self):
        if not p.isConnected(self.env.CLIENT):
            QCoreApplication.quit()
            return
        self.sim_time_s += 1 / CONTROL_FREQ
        action = {}
        for drone in range(self.NB_OF_DRONES):
            state = self.env._getDroneStateVector(drone)
            position = state[:3]
            self.update_battery(drone, position)
            target, velocity = self.compute_target(drone, position)
            action[str(drone)], _, _ = self.controllers[drone].computeControlFromState(
                control_timestep=1 / CONTROL_FREQ,
                state=state,
                target_pos=target,
                target_vel=velocity,
                target_rpy=np.zeros(3),
            )
        self.env.step(action)
        if self.osc_client is not None:
            self.send_simulation_data_via_osc()

    def send_simulation_data_via_osc(self):
        # La position publiée vient du dernier pas de physique PyBullet.
        for drone, position in enumerate(self.env.pos):
            self.send_osc(DRONE_POSITION_ADDRESS, [drone, *map(float, position)])
        # Trajet prévu : renvoyé à chaque nouveau trajet, point atteint ou pause au pad.
        for drone, follower in enumerate(self.followers):
            legs = follower.legs if follower is not None else []
            if (follower, len(legs)) != self.sent_routes[drone]:
                points = [float(coordinate) for point, _speed in legs for coordinate in point]
                self.send_osc(DRONE_ROUTE_ADDRESS, [drone, *points])
                self.sent_routes[drone] = (follower, len(legs))

    def start_simulation(self):
        self.simulation_timer.start(CONTROL_RATE)

    def stop_simulation(self):
        self.simulation_timer.stop()

    def close_env(self):
        if p.isConnected(self.env.CLIENT):
            self.env.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--plan", type=Path, default=PLAN, help="Plan JSON exporté depuis Coverage Core")
    parser.add_argument("--gui", action="store_true")
    parser.add_argument("--seconds", type=float, default=0, help="Durée du test, 0 = jusqu'à l'arrêt")
    parser.add_argument("--unity", nargs="?", type=int, const=OSC_UNITY_PORT, metavar="PORT",
                        help=f"Envoyer les positions en OSC sur {OSC_IP} (port {OSC_UNITY_PORT} par défaut)")
    args = parser.parse_args()

    plan = json.loads(args.plan.read_text(encoding="utf-8"))
    app = QApplication(sys.argv) if args.gui else QCoreApplication(sys.argv)
    signal.signal(signal.SIGINT, lambda *_: app.quit())
    controller = MultiDroneNavAutoController(plan, args.gui, args.unity)
    if args.seconds:
        QTimer.singleShot(int(args.seconds * 1000), app.quit)
    exit_code = app.exec()
    controller.stop_simulation()
    controller.close_env()
    sys.exit(exit_code)
