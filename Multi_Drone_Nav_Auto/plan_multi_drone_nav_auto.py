"""Appelé au lancement par le contrôleur, dans le Python de coverage_core."""
import json
import sys
from pathlib import Path

core = Path(__file__).resolve().parents[2] / "coverage_core"
sys.path.insert(0, str(core))

from gui import geo
from planning.eamcpp import plan_eamcpp
from planning.planner import PlannedRoute


def prepare_mission(mission_path, output_path):
    """Au lancement : charger la solution ou calculer les routes, puis exporter en mètres."""
    mission = json.loads(mission_path.read_text(encoding="utf-8-sig"))
    params = mission["params"]
    home = mission["home_scene"]
    areas = []
    nfzs = []
    for shape in mission["shapes"]:
        if shape["role"] == "area":
            areas.append(shape["vertices"])
        else:
            nfzs.append(shape["vertices"])

    routes = []
    if mission.get("solution"):
        for route in mission["solution"]["routes"]:
            routes.append(PlannedRoute(route["gps"], route["color"], route.get("cov")))
    else:
        routes, _ = plan_eamcpp(
            output_path.parent, areas, nfzs, geo.scene_to_gps(*home), params,
            log=print, workName="eamcpp_multi_drone_nav_auto")

    # L'origine physique est le point de départ de la mission.
    local_routes = []
    for route in routes:
        points = []
        for x, y, altitude, speed in route.xyz:
            points.append([x - home[0], y - home[1], altitude, speed])
        local_routes.append(points)
    output_path.write_text(json.dumps({"params": params, "routes": local_routes}, indent=2))
    print(f"Plan enregistré : {output_path}")


if __name__ == "__main__":
    prepare_mission(Path(sys.argv[1]), Path(sys.argv[2]))
