"""Optional direct comparison with MATLAB functions. No project startup or SLX load."""

import json
import subprocess
from dataclasses import asdict
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np

from fixedwing.design import analytical
from fixedwing.model import Aircraft, air, rhs
from fixedwing.trim import trim

ROOT = Path(__file__).resolve().parents[1]
MATLAB = """
addpath(fullfile(src,'Dynamics'),'-begin');
addpath(fullfile(src,'Linearization'),'-begin');
assert(strcmpi(which('LinearizeUtilities'),fullfile(src,'Linearization','LinearizeUtilities.m')));
data=jsondecode(fileread('cases.json'));
for i=1:numel(data)
    c=data(i);
    d=EOM6dof(0,c.x,c.u,c.a);
    out(i).dx=[-d.dh_dt d.dphi_dt d.dtheta_dt d.dpsi_dt d.du_dt d.dv_dt d.dw_dt d.dp_dt d.dq_dt d.dr_dt];
    L=LinearizeUtilities.GenLinearizedLngDynamicSS(c.a,false);
    T=LinearizeUtilities.GenLinearizedLatDynamicSS(c.a,false);
    out(i).long=[L.A L.B; L.C L.D];
    out(i).lat=[T.A T.B; T.C T.D];
end
fp=fopen('reference.json','w');
fprintf(fp,'%s',jsonencode(out));
fclose(fp);
"""


def compare(src=ROOT.parent / "UAV"):
    a = Aircraft(thrust_scale=1.0)
    inputs, expected = [], []
    for va, climb, radius in [(25, 0, 0), (25, 2, 200), (22, 0, -200)]:
        t = trim(a, va, climb, radius)
        lng, lat = analytical(a, t)
        mav = asdict(a)
        mav.update({f"Gamma{i}": g for i, g in enumerate(a.gamma, 1)})
        mav.update(
            zip(
                [
                    "pn0",
                    "pe0",
                    "pd0",
                    "phi0",
                    "theta0",
                    "psi0",
                    "u0",
                    "v0",
                    "w0",
                    "p0",
                    "q0",
                    "r0",
                ],
                t.x,
            )
        )
        mav.update(zip(["Va0", "alpha0", "beta0"], air(t.x)))
        mav.update(zip(["dMtr", "dEle", "dAil", "dRud"], t.cmd))
        for perturb in (0.0, 1.0):
            x = t.x + perturb * np.array(
                [0, 0, 0, 0.03, 0.04, 0.05, -1, 0.3, 0.2, 0.1, 0.2, -0.1]
            )
            u = t.cmd + perturb * np.array([0.05, 0.03, -0.02, 0.01])
            X = dict(zip(["phi", "theta", "psi", "u", "v", "w", "p", "q", "r"], x[3:]))
            U = dict(
                zip(
                    ["alpha_rad", "beta_rad", "dMtr", "dEle", "dAil", "dRud"],
                    [*air(x)[1:], *u],
                )
            )
            inputs.append({"a": mav, "x": X, "u": U})
            expected.append(
                {
                    "dx": rhs(a, x, u)[2:],
                    "long": np.block([[lng.A, lng.B], [lng.C, lng.D]]),
                    "lat": np.block([[lat.A, lat.B], [lat.C, lat.D]]),
                }
            )
    with TemporaryDirectory(dir=ROOT) as folder:
        tmp = Path(folder)
        (tmp / "cases.json").write_text(json.dumps(inputs))

        def quote(p):
            return str(p).replace("'", "''")

        script = f"src='{quote(src)}';\n" + MATLAB
        (tmp / "check_ref.m").write_text(script)
        subprocess.run(
            ["matlab", "-wait", "-sd", str(tmp), "-batch", "check_ref"],
            cwd=tmp,
            check=True,
            timeout=180,
        )
        reference = json.loads((tmp / "reference.json").read_text())
    assert len(reference) == len(expected)
    for k in ("long", "lat"):
        for i in [0, 2, 4]:
            diff = expected[i][k] - reference[i][k]
            for r, c in zip(*np.where(abs(diff) > 1e-9)):
                print(k, i, r, c, expected[i][k][r, c], reference[i][k][r][c])
    for k in ("dx", "long", "lat"):
        error = max(np.max(np.abs(v[k] - r[k])) for v, r in zip(expected, reference))
        print(k, "maximum absolute error", error)
        assert error < 1e-9


if __name__ == "__main__":
    compare()
