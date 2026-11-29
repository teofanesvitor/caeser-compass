import numpy as np
from numpy import sin, cos, pi, tan, arccos


class WellTrajectory:
    def __init__(
            self,
            md,
            inc,
            azi,
            north_offset=0.0,
            east_offset=0.0,
            vs_azimuth=None
    ):
        """
        md  : lista de measured depth (m)
        inc : lista de inclinação (graus)
        azi : lista de azimute (graus, 0° = Norte, sentido horário)

        north_offset : offset Norte da cabeça do poço
        east_offset  : offset Leste da cabeça do poço
        vs_azimuth   : azimute da vertical section (graus)
                       se None, será calculado automaticamente
        """

        if not (len(md) == len(inc) == len(azi)):
            raise ValueError("MD, Inclinação e Azimute devem ter o mesmo tamanho")

        if len(md) < 2:
            raise ValueError("As listas devem ter tamanho maior que 1")

        self.md = np.array(md, dtype=float)
        self.inc = np.radians(inc)
        self.azi = np.radians(azi)

        self.north_offset = float(north_offset)
        self.east_offset = float(east_offset)

        self.user_vs_azimuth = (
            None if vs_azimuth is None
            else np.radians(vs_azimuth)
        )

        self._compute()

    def _compute(self):
        n = len(self.md)

        self.north = np.zeros(n)
        self.east = np.zeros(n)
        self.tvd = np.zeros(n)

        # Offset inicial da cabeça do poço
        self.north[0] = self.north_offset
        self.east[0] = self.east_offset

        self.horizontal_disp = np.zeros(n)
        self.traj_azimuth = np.zeros(n)
        self.vs = np.zeros(n)

        self.dls = np.zeros(n)
        self.build = np.zeros(n)
        self.turn = np.zeros(n)
        self.toolface = np.zeros(n)

        for i in range(1, n):
            dmd = self.md[i] - self.md[i - 1]

            inc1, inc2 = self.inc[i - 1], self.inc[i]
            azi1, azi2 = self.azi[i - 1], self.azi[i]

            # Dogleg angle
            dogleg = np.arccos(
                np.clip(
                    np.cos(inc1) * np.cos(inc2) +
                    np.sin(inc1) * np.sin(inc2) * np.cos(azi2 - azi1),
                    -1.0,
                    1.0
                )
            )

            # Ratio factor
            rf = (
                1.0 if abs(dogleg) < 1e-10
                else 2 / dogleg * np.tan(dogleg / 2)
            )

            # Incrementos
            dN = 0.5 * dmd * (
                    np.sin(inc1) * np.cos(azi1) +
                    np.sin(inc2) * np.cos(azi2)
            ) * rf

            dE = 0.5 * dmd * (
                    np.sin(inc1) * np.sin(azi1) +
                    np.sin(inc2) * np.sin(azi2)
            ) * rf

            dTVD = 0.5 * dmd * (
                    np.cos(inc1) + np.cos(inc2)
            ) * rf

            # Acumulados
            self.north[i] = self.north[i - 1] + dN
            self.east[i] = self.east[i - 1] + dE
            self.tvd[i] = self.tvd[i - 1] + dTVD

            # Afastamento horizontal e azimute da trajetória
            self.horizontal_disp[i] = np.hypot(
                self.north[i],
                self.east[i]
            )

            self.traj_azimuth[i] = np.arctan2(
                self.east[i],
                self.north[i]
            )

            # Dog Leg Severity (°/30m)
            self.dls[i] = (
                np.degrees(dogleg) / dmd * 30
                if dmd != 0 else 0
            )

            # Build e Turn (°/30m)
            self.build[i] = (
                np.degrees(inc2 - inc1) / dmd * 30
                if dmd != 0 else 0
            )

            tol = 1e-10

            # Tolerância de "trajetória reta" para fins de TOOLFACE.
            #
            # A fórmula geral do toolface (abaixo) divide duas grandezas
            # que tendem a zero quando o dogleg tende a zero (num ~ O(dl²),
            # den ~ O(dl)), então perto de dl=0 ela é instável e, no
            # limite, tende a 90° em vez de 0° — mesmo quando o trecho é,
            # na prática, reto. Isso costuma aparecer quando o solver de
            # ajuste de alvo (least_squares) converge para uma solução
            # cujo Inc/Azi ficam quase idênticos aos do ponto anterior,
            # mas não bit-a-bit iguais (ex.: 78.00°->78.02°), gerando um
            # dogleg residual da ordem de 1e-4 a 1e-5 rad que é ruído
            # numérico, não curvatura real.
            #
            # Como Inc/Azi de engenharia são arredondados em 2 casas
            # decimais (DECIMAL_PLACES=2 em dogleg_tf.py), esse ruído
            # residual do solver fica tipicamente abaixo de ~0.01°-0.02°
            # (~2e-4 a 4e-4 rad). Usamos 1e-3 rad (~0.057°) como corte:
            # suficiente para engolir o ruído, e ainda muito menor que
            # qualquer curva real de interesse (DLS mínimos de projeto
            # produzem doglegs de vários graus nos comprimentos usados
            # aqui).
            straight_tol = 1e-3

            # ==========================================================
            # TURN
            # ==========================================================
            #
            # O azimute de um ponto vertical (Inc = 0) é indefinido.
            # Portanto, não existe "turn" físico quando:
            #   1) o trecho começa na vertical; ou
            #   2) o trecho termina na vertical.
            #
            # Nos demais casos, o turn usa a menor diferença angular
            # assinada entre os azimutes, evitando erros em 0/360°.
            # ==========================================================

            starting_from_vertical = abs(inc1) < tol
            ending_at_vertical = abs(inc2) < tol

            if starting_from_vertical or ending_at_vertical or dmd == 0:
                self.turn[i] = 0.0
            else:
                delta_azi_deg = (
                    np.degrees(azi2 - azi1) + 180.0
                ) % 360.0 - 180.0

                self.turn[i] = delta_azi_deg / dmd * 30.0

            # ==========================================================
            # TOOLFACE
            # ==========================================================
            #
            # Casos singulares:
            #   - início vertical: o azimute do novo trecho define o
            #     toolface;
            #   - final vertical: o azimute final é indefinido, então
            #     o toolface deve ser obtido diretamente da geometria
            #     da curva, sem usar o sinal do turn.
            #
            # Para trechos não singulares, mantém-se a convenção atual:
            # o sinal do turn determina o lado do toolface.
            # ==========================================================

            if starting_from_vertical:

                self.toolface[i] = normalize_angle_deg(
                    np.degrees(azi2)
                )

            elif abs(dogleg) < straight_tol:

                # Trajetória reta (dogleg abaixo do ruído numérico)
                self.toolface[i] = 0.0

            else:

                num = (
                    np.cos(inc1) * np.cos(dogleg)
                    - np.cos(inc2)
                )

                den = (
                    np.sin(inc1) * np.sin(dogleg)
                )

                if abs(den) < straight_tol:
                    self.toolface[i] = 0.0

                else:
                    arg = np.clip(num / den, -1.0, 1.0)
                    tf = np.degrees(np.arccos(arg))

                    if ending_at_vertical:
                        # Ex.: 35.49°/33.69° -> 0°/0°
                        # A geometria fornece 180° para esta curva.
                        self.toolface[i] = normalize_angle_deg(tf)
                    else:
                        self.toolface[i] = (
                            np.sign(self.turn[i]) * tf
                        )

        # ==========================================================
        # VS Azimuth
        # ==========================================================

        if self.user_vs_azimuth is None:

            deltaN = self.north[-1] - self.north[0]
            deltaE = self.east[-1] - self.east[0]

            self.vs_azimuth = np.arctan2(deltaE, deltaN)

        else:

            self.vs_azimuth = self.user_vs_azimuth

        # Vertical Section
        self.vs = (
                self.north * np.cos(self.vs_azimuth) +
                self.east * np.sin(self.vs_azimuth)
        )

    def results(self):
        return {
            "MD": self.md,
            "Inclination": np.degrees(self.inc),
            "Azimuth": np.degrees(self.azi),
            "North": self.north,
            "East": self.east,
            "TVD": self.tvd,
            "Horizontal Displacement": self.horizontal_disp,
            "Trajectory Azimuth (deg)": np.degrees(self.traj_azimuth),
            "VS Azimuth (deg)": np.degrees(self.vs_azimuth),
            "Vertical Section": self.vs,
            "DLS (deg/30m)": self.dls,
            "Build (deg/30m)": self.build,
            "Turn (deg/30m)": self.turn,
            "Toolface (deg)": self.toolface
        }


# =========================
# Converção
# =========================


def rad2deg(x):

    return x * 180 / pi


def deg2rad(x):

    return x * pi / 180


def normalize_angle_deg(a):
    return a % 360


def normalize_angle_rad(a):
    return a % 2*pi


# =========================
# TARGET CHECK (NOVO)
# =========================

TOL = 1e-3  # ~0 (1 mm)


def target_reached(point, target, tolerance=TOL):
    if target is None:
        return False
    else:
        dtvd = abs(point["verticalDepth"] - target["tvd"])
        dns = abs(point["ns"] - target["ns"])
        dew = abs(point["ew"] - target["ew"])

    return (
        dtvd <= tolerance and
        dns <= tolerance and
        dew <= tolerance
    )


# =========================
# GEOMETRIA
# =========================

def spatial_angle(theta1, phi1, theta2, phi2):
    val = (
        cos(theta1) * cos(theta2)
        + sin(theta1) * sin(theta2) * cos(phi2 - phi1)
    )
    val = np.clip(val, -1.0, 1.0)
    return arccos(val)


def gamma_factor(length, eps):
    if abs(eps) < 1e-12:
        return length / 2
    return length / 2 * (2 / eps) * tan(eps / 2)


def estimated(dn, de, dtvd, theta0, phi0):

    theta_est = np.arctan2(dtvd, np.sqrt(dn*dn + de*de)) if (
            theta0 == 0) else abs(np.arctan2(dtvd, np.sqrt(dn*dn + de*de)) - theta0)

    aux = normalize_angle_rad(np.arctan2(de, dn))
    phi_est = aux if phi0 == 0 else abs(aux - phi0)

    dist = np.linalg.norm([dn, de, dtvd])

    return [
        theta_est,
        phi_est,
        dist
    ]