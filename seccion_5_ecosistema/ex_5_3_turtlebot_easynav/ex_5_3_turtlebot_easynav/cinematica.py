"""Cinemática diferencial y odometría por encoders (sin ROS ni MuJoCo).

Robot diferencial con ruedas de radio r separadas una distancia L:
    v = r (ω_d + ω_i) / 2            ω_i = (v − ω L/2) / r
    ω = r (ω_d − ω_i) / L            ω_d = (v + ω L/2) / r
"""
import math


def ruedas_desde_twist(v: float, w: float, r: float, separacion: float,
                       w_max: float = math.inf) -> tuple[float, float]:
    """Velocidades de rueda (izq, der) en rad/s para un (v, ω) del robot.

    Si alguna rueda supera ``w_max`` se escalan las dos por igual: se conserva
    la curvatura v/ω (la trayectoria) y solo se reduce la rapidez.
    """
    wi = (v - w * separacion / 2) / r
    wd = (v + w * separacion / 2) / r
    escala = max(abs(wi), abs(wd)) / w_max
    if escala > 1:
        wi, wd = wi / escala, wd / escala
    return wi, wd


class OdometriaRuedas:
    """Integra la pose (x, y, θ) a partir de los ángulos de los encoders.

    Con incrementos Δφ_i, Δφ_d entre dos lecturas:
        Δs = r (Δφ_d + Δφ_i) / 2,   Δθ = r (Δφ_d − Δφ_i) / L
    y se avanza con el rumbo del punto medio (θ + Δθ/2), que es exacto para un
    arco de circunferencia salvo términos de orden Δθ³.
    El marco "odom" coincide con la pose del robot en la primera lectura.
    """

    def __init__(self, r: float, separacion: float):
        self.r, self.L = r, separacion
        self.x = self.y = self.theta = 0.0
        self.v = self.w = 0.0
        self._previo = None

    def actualizar(self, phi_i: float, phi_d: float, dt: float) -> None:
        if self._previo is None:
            self._previo = (phi_i, phi_d)
            return
        di, dd = phi_i - self._previo[0], phi_d - self._previo[1]
        self._previo = (phi_i, phi_d)
        ds = self.r * (dd + di) / 2
        dth = self.r * (dd - di) / self.L
        medio = self.theta + dth / 2
        self.x += ds * math.cos(medio)
        self.y += ds * math.sin(medio)
        self.theta = math.atan2(math.sin(self.theta + dth), math.cos(self.theta + dth))
        if dt > 0:
            self.v, self.w = ds / dt, dth / dt


def quat_yaw(theta: float) -> tuple[float, float, float, float]:
    """Cuaternión (w, x, y, z) de un giro θ alrededor de Z."""
    return math.cos(theta / 2), 0.0, 0.0, math.sin(theta / 2)


def yaw_de_quat(w: float, x: float, y: float, z: float) -> float:
    """Ángulo de guiñada de un cuaternión (w, x, y, z)."""
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
