"""US Standard Atmosphere 1976 model (0 to 86 km geometric/geopotential altitude)."""
from dataclasses import dataclass
import math

R_AIR = 287.05287       # Specific gas constant for dry air [J/(kg*K)]
GAMMA = 1.4             # Ratio of specific heats
G0 = 9.80665            # Standard gravity [m/s^2]
R_EARTH = 6356766.0     # Effective Earth radius [m]

# (base_geopotential_m, base_temp_K, lapse_rate_K_per_m, base_pressure_Pa)
_LAYERS = [
    (0.0,     288.15, -0.0065, 101325.0),
    (11000.0, 216.65,  0.0000, 22632.06397346291),
    (20000.0, 216.65,  0.0010, 5474.8886696777745),
    (32000.0, 228.65,  0.0028, 868.0186847552279),
    (47000.0, 270.65,  0.0000, 110.90630555496608),
    (51000.0, 270.65, -0.0028, 66.93887311868734),
    (71000.0, 214.65, -0.0020, 3.956420428040732),
]


@dataclass(frozen=True)
class AtmoState:
    altitude_m: float
    temperature_k: float
    pressure_pa: float
    density_kgm3: float
    speed_of_sound_mps: float
    gravity_mps2: float


def get_atmosphere(alt_m: float) -> AtmoState:
    """Return US Standard Atmosphere 1976 properties at geometric altitude alt_m."""
    z = max(0.0, min(alt_m, 86000.0))
    h = (R_EARTH * z) / (R_EARTH + z)
    g = G0 * (R_EARTH / (R_EARTH + z)) ** 2

    layer = _LAYERS[0]
    for candidate in _LAYERS:
        if h >= candidate[0]:
            layer = candidate
        else:
            break

    h_b, t_b, lapse, p_b = layer
    dh = h - h_b
    temp = t_b + lapse * dh

    if abs(lapse) < 1e-12:
        pressure = p_b * math.exp(-G0 * dh / (R_AIR * t_b))
    else:
        pressure = p_b * (temp / t_b) ** (-G0 / (R_AIR * lapse))

    density = pressure / (R_AIR * temp)
    a = math.sqrt(GAMMA * R_AIR * temp)
    return AtmoState(
        altitude_m=z,
        temperature_k=temp,
        pressure_pa=pressure,
        density_kgm3=density,
        speed_of_sound_mps=a,
        gravity_mps2=g,
    )


def pressure_to_altitude(pressure_pa: float) -> float:
    """Invert US76 pressure to approximate geometric altitude (valid 0-47 km)."""
    p = max(1.0, min(pressure_pa, 101325.0))
    idx = 0
    for i, layer in enumerate(_LAYERS):
        if p <= layer[3]:
            idx = i
        else:
            break
    h_b, t_b, lapse, p_b = _LAYERS[idx]
    if abs(lapse) < 1e-12:
        h = h_b - (R_AIR * t_b / G0) * math.log(p / p_b)
    else:
        t = t_b * (p / p_b) ** (-R_AIR * lapse / G0)
        h = h_b + (t - t_b) / lapse
    return (R_EARTH * h) / max(1.0, (R_EARTH - h))
