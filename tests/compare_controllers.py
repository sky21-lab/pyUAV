"""Matched simulated gust trials for the README controller comparison."""

from dataclasses import replace

import numpy as np

from fixedwing.advanced import Advanced
from fixedwing.design import Schedule
from fixedwing.model import Aircraft
from fixedwing.pid import PID, PIDGains
from fixedwing.sensors import SensorConfig
from fixedwing.simulation import Scenario, simulate_at
from fixedwing.trim import trim
from fixedwing.tuning import Targets, tune


def comparison(seeds=(42, 43, 44)):
    a = Aircraft()
    t = trim(a)
    case = Scenario(
        duration=18, wind_e=5, wind_d=1, speed_step=0, height_step=0, heading_step=0
    )
    lqr = Schedule(a, t, t.speed)
    pid = PID(a, t, PIDGains())
    designs = {
        "scheduled": lqr,
        "optimized": tune(a, t, lqr, Targets())[0],
        "pid": pid,
        "optimized_pid": tune(a, t, pid, Targets())[0],
        "lqg": Advanced(a, t, t.speed, 1, 24, "lqg", case.lqg_noise),
        "hinf": Advanced(a, t, t.speed, 1, 24, "hinf", case.hinf_margin),
    }
    for mode, ctrl in designs.items():
        metrics = []
        for seed in seeds:
            result = simulate_at(
                a,
                replace(case, mode=mode),
                t,
                ctrl,
                sensors=SensorConfig(seed=seed, feedback="ekf", noise=2),
            )
            samples = np.asarray(result["samples"]).T
            s = dict(zip(result["columns"], samples))
            mask = s["time"] >= case.event
            heading = np.unwrap(s["psi"] - s["heading_ref"])
            metrics.append(
                [
                    np.max(np.abs((s["Va"] - s["speed_ref"])[mask])),
                    np.max(np.abs((s["pd"] + s["height_ref"])[mask])),
                    np.max(np.abs(np.degrees(heading[mask]))),
                    np.sqrt(np.mean(np.degrees(np.diff(s["elevator"][mask])) ** 2)),
                    np.mean(s["saturated"][mask]) * 100,
                ]
            )
        yield mode, np.mean(metrics, axis=0)


if __name__ == "__main__":
    print(
        "Controller   | Peak speed | Peak height | Peak heading | RMS elevator change | Saturation %"
    )
    for mode, values in comparison():
        print(f"{mode:14}", " ".join(f"{v:10.4f}" for v in values))
