"""Local pyUAV dashboard. No vehicle links or external services."""

import json
from dataclasses import asdict

import numpy as np
from flask import Flask, jsonify, request

from fixedwing.navigation import Mission
from fixedwing.operating import point_action
from fixedwing.parts_api import parts
from fixedwing.pid import PIDGains, PIDSchedule, parse_pid
from fixedwing.sensors import SensorConfig
from fixedwing.simulation import Aircraft, Scenario, run
from fixedwing.tuning import Targets

app = Flask(__name__)
app.register_blueprint(parts)
app.config["MAX_CONTENT_LENGTH"] = 65536
RUNWAY = dict(mode="scheduled_pid", speed=20, altitude=30, speed_step=6, height_step=0, heading_step=0, height_rate=1.5)
PRESETS = {
    "Climb and turn": {},
    "Full flight": dict(RUNWAY, profile="full", duration=80),
    "Takeoff": dict(RUNWAY, profile="takeoff", duration=40),
    "Landing": dict(RUNWAY, profile="landing", speed_step=0, duration=40),
    "Level trim": {
        "speed_step": 0,
        "height_step": 0,
        "heading_step": 0,
        "mode": "open",
    },
    "Speed transition": {
        "speed": 20,
        "speed_step": 10,
        "height_step": 0,
        "heading_step": 0,
    },
    "Climbing orbit": {
        "climb": 1,
        "radius": 200,
        "speed_step": 0,
        "height_step": 0,
        "heading_step": 0,
        "duration": 60,
    },
    "Crosswind gust": {
        "wind_e": 5,
        "wind_d": 1,
        "speed_step": 0,
        "height_step": 0,
        "heading_step": 0,
    },
    "Elevator pulse": {
        "elevator_pulse": 2,
        "speed_step": 0,
        "height_step": 0,
        "heading_step": 0,
        "duration": 15,
    },
}


@app.get("/")
def index():
    return app.send_static_file("index.html")


@app.get("/api/config")
def config():
    return jsonify(
        aircraft=asdict(Aircraft()),
        sensors=asdict(SensorConfig()),
        mission=asdict(Mission()),
        pid=asdict(PIDGains()),
        pid_schedule=asdict(PIDSchedule.default()),
        presets=[
            {"name": name, "settings": asdict(Scenario(**values))}
            for name, values in PRESETS.items()
        ]
        + [
            {
                "name": "Waypoint navigation",
                "mission": True,
                "settings": asdict(
                    Scenario(duration=110, speed_step=0, height_step=0, heading_step=0)
                ),
            }
        ],
    )


@app.post("/api/run")
@app.post("/api/point/<action>")
def simulate(action=None):
    data = request.get_json()
    try:
        if not isinstance(data, dict):
            raise TypeError("Expected scenario and aircraft settings")
        with np.errstate(divide="raise", invalid="raise", over="raise"):
            result = (
                point_action(action, data)
                if action
                else run(
                    Aircraft(**data.get("aircraft", {})),
                    Scenario(**data.get("scenario", {})),
                    mission=Mission(**data["mission"]) if "mission" in data else None,
                    sensors=SensorConfig(**data.get("sensors", {})),
                    targets=Targets(**data["targets"]) if "targets" in data else None,
                    pid=parse_pid(data["pid"]) if "pid" in data else None,
                )
            )
        return app.response_class(
            json.dumps(result, allow_nan=False), mimetype="application/json"
        )
    except (ValueError, TypeError, ArithmeticError, np.linalg.LinAlgError) as exc:
        return jsonify(error=str(exc)), 422


if __name__ == "__main__":
    app.run(host="127.0.0.1", port=8050, debug=False)
