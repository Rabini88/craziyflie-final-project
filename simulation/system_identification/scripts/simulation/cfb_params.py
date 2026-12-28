"""All numbers of the simulated drone, in SI units.

The defaults come from the table in ../../experiment_protocols.md (section 2.4).
They are NOT our measurements. After the experiments, load_params() replaces them
with the values in results/<config>/params.json.
"""
import json
from dataclasses import asdict, dataclass, fields, replace
from pathlib import Path

G = 9.81
RAD_S_PER_RPM = 2 * 3.141592653589793 / 60


@dataclass
class CFBParams:
    # body
    m: float = 0.0405           # kg, 37 g with guards plus decks (guess)
    x_CoG: float = 0.0008       # m, invented, so that E1 has something to find
    y_CoG: float = -0.0005      # m, invented
    z_CoG: float = 0.0020       # m, invented
    ell: float = 0.0354         # m, lever arm
    R_p: float = 0.0275         # m, propeller radius (guess)
    I_xx: float = 2.5e-5        # kg m^2, Crazyflow
    I_yy: float = 2.8e-5
    I_zz: float = 4.9e-5
    # motors
    k_F: float = 3.8e-8         # N s^2/rad^2, Crazyflow at hover
    c_0: float = 310.0          # rad/s
    c_1: float = 630.0          # rad/(s V)
    k_M: float = 2.0e-10        # N m s^2/rad^2, between the published values
    J_m: float = 5.0e-8         # kg m^2, Graefe et al.
    tau_m: float = 0.050        # s, Graefe et al.
    # air: Foerster's values for the older brushed drone
    K_D_perp: float = -9.18e-7  # kg/rad
    K_D_par: float = -10.31e-7

    @property
    def inertia(self):
        return (self.I_xx, self.I_yy, self.I_zz)

    @property
    def cog(self):
        return (self.x_CoG, self.y_CoG, self.z_CoG)

    @property
    def hover_speed(self):
        """Rotor speed in hover [rad/s]."""
        return (self.m * G / (4 * self.k_F)) ** 0.5


def load_params(path):
    """Read params.json from the analysis. Missing parameters keep the default."""
    measured = json.loads(Path(path).read_text(encoding="utf-8"))
    names = [f.name for f in fields(CFBParams)]
    values = {n: measured[n]["value"] for n in names if n in measured}
    missing = [n for n in names if n not in values]
    if missing:
        print(f"NOT MEASURED YET, literature value used: {', '.join(missing)}")
    return replace(CFBParams(), **values)


def to_dict(params):
    return asdict(params)
