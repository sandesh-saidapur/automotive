"""Gearbox layout design (phase 8).

Turns the ratios from phase 3 and 4 into real gears. A race gearbox is a two-shaft
layout: every gear pair sits between the same input shaft and output shaft, so every
pair shares one centre distance. With one module (tooth size), that means the tooth
counts of every pair add up to roughly the same total. Small differences are taken up
by profile shift (cutting the teeth slightly further in or out), which this model allows
up to one tooth either way.

The design loop:

1. For a module ``m`` and tooth sum ``N`` (centre distance ``a = m N / 2``), pick the
   driver and driven tooth counts for each ratio that land closest to it.
2. Size each pair's face width so that tooth root bending (Lewis) and surface contact
   (Hertz, ISO 6336 style factors) stay under the material limits at peak input torque.
3. Keep the most compact design (smallest centre distance, then lightest gears) that
   meets the ratio tolerance, the minimum tooth count and the face width limits.

The final drive is split into a spur drop gear and a bevel (crown wheel and pinion), as
in most rear-wheel-drive race gearboxes.

Units: mm, N, N*m, MPa, kg.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from brakelab.powertrain import RPM, Engine, Gearbox, Motor

STEEL_DENSITY = 7.85e-6  # kg/mm^3

# Lewis form factor for 20 degree full-depth spur teeth (Shigley, table 14-2).
_LEWIS_Z = (12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 24, 26, 28, 30, 34, 38, 43, 50, 60, 75, 100)
_LEWIS_Y = (
    0.245,
    0.261,
    0.277,
    0.290,
    0.296,
    0.303,
    0.309,
    0.314,
    0.322,
    0.328,
    0.331,
    0.337,
    0.346,
    0.353,
    0.359,
    0.371,
    0.384,
    0.397,
    0.409,
    0.422,
    0.435,
    0.447,
)


def lewis_form_factor(z: int) -> float:
    """Lewis form factor Y for ``z`` teeth (interpolated, flat beyond the table)."""
    return float(np.interp(z, _LEWIS_Z, _LEWIS_Y))


@dataclass(frozen=True)
class Material:
    """Gear steel limits for the design load case.

    Representative of a case-carburised, shot-peened and superfinished race gear steel
    designed for a short life at peak torque (a few races), not a road car's life.
    """

    name: str
    bending_limit: float  # MPa, allowable root stress
    contact_limit: float  # MPa, allowable Hertz stress
    elastic_coefficient: float = 189.8  # ZE, sqrt(MPa), steel on steel


RACE_GEAR_STEEL = Material("carburised race steel", bending_limit=1400.0, contact_limit=2500.0)
ROAD_GEAR_STEEL = Material("carburised road steel", bending_limit=500.0, contact_limit=1450.0)


@dataclass(frozen=True)
class DesignRules:
    modules: tuple[float, ...] = (2.0, 2.25, 2.5, 2.75, 3.0, 3.25, 3.5, 4.0)
    tooth_sums: tuple[int, ...] = tuple(range(36, 101))
    min_teeth: int = 14  # smallest pinion (profile shift avoids undercut down to here)
    ratio_tolerance: float = 0.01  # relative
    min_face: float = 6.0  # mm
    max_face: float = 22.0  # mm
    max_face_to_diameter: float = 1.0
    application_factor: float = 1.0  # KA: 1 because the load case is already peak torque
    dynamic_factor: float = 1.10  # KV
    contact_zone_factor: float = 2.49  # ZH, 20 degree spur
    contact_ratio_factor: float = 0.90  # Z-epsilon
    gap: float = 4.0  # mm axial clearance between gears
    selector: float = 14.0  # mm per selector (one per two gears)


@dataclass(frozen=True)
class GearPair:
    label: str
    z_driver: int
    z_driven: int
    target_ratio: float
    module: float
    face: float  # mm
    driver_torque: float  # N*m

    @property
    def ratio(self) -> float:
        return self.z_driven / self.z_driver

    @property
    def ratio_error(self) -> float:
        return self.ratio / self.target_ratio - 1.0

    @property
    def d_driver(self) -> float:
        return self.module * self.z_driver

    @property
    def d_driven(self) -> float:
        return self.module * self.z_driven

    @property
    def tangential_force(self) -> float:
        return 2000.0 * self.driver_torque / self.d_driver

    def bending_stress(self, rules: DesignRules) -> float:
        """Lewis root stress on the weaker (fewer teeth) gear, MPa."""
        y = lewis_form_factor(min(self.z_driver, self.z_driven))
        k = rules.application_factor * rules.dynamic_factor
        return k * self.tangential_force / (self.face * self.module * y)

    def contact_stress(self, rules: DesignRules, material: Material) -> float:
        """Hertz contact stress, MPa (ISO 6336 form)."""
        u = max(self.ratio, 1.0 / self.ratio)
        d_small = min(self.d_driver, self.d_driven)
        k = rules.application_factor * rules.dynamic_factor
        f_small = self.tangential_force  # same force on both gears
        return (
            material.elastic_coefficient
            * rules.contact_zone_factor
            * rules.contact_ratio_factor
            * math.sqrt(k * f_small / (self.face * d_small) * (u + 1.0) / u)
        )

    @property
    def mass(self) -> float:
        """Mass of both gear blanks (solid discs at pitch diameter, 70% for lightening)."""
        area = math.pi / 4.0 * (self.d_driver**2 + self.d_driven**2)
        return 0.7 * STEEL_DENSITY * area * self.face


def required_face(
    z1: int, z2: int, module: float, torque: float, rules: DesignRules, material: Material
) -> float:
    """Smallest face width (mm) that keeps bending and contact stress under the limits."""
    probe = GearPair("", z1, z2, z2 / z1, module, 1.0, torque)
    b_bend = probe.bending_stress(rules) / material.bending_limit
    b_contact = (probe.contact_stress(rules, material) / material.contact_limit) ** 2
    return max(rules.min_face, b_bend, b_contact)


def best_teeth(ratio: float, tooth_sum: int, min_teeth: int) -> tuple[int, int]:
    """Driver and driven tooth counts closest to ``ratio`` with a sum within one tooth."""
    best = None
    for s in (tooth_sum - 1, tooth_sum, tooth_sum + 1):
        z1 = round(s / (1.0 + ratio))
        for c in (z1 - 1, z1, z1 + 1):
            z2 = s - c
            if min(c, z2) < min_teeth:
                continue
            err = abs(z2 / c / ratio - 1.0) + 1e-6 * abs(s - tooth_sum)
            if best is None or err < best[0]:
                best = (err, c, z2)
    if best is None:
        raise ValueError("no tooth counts fit")
    return best[1], best[2]


def peak_input_torque(engine: Engine, motor: Motor) -> float:
    """Largest engine plus motor torque on the gearbox input, N*m."""
    rpms = np.arange(engine.torque_curve[0][0], engine.rev_limit, 50.0)
    return float(max(engine.torque(r * RPM) + motor.torque(r * RPM) for r in rpms))


@dataclass(frozen=True)
class GearboxDesign:
    module: float
    tooth_sum: int
    pairs: tuple[GearPair, ...]  # forward gears, first gear first
    drop: GearPair
    bevel_pinion: int
    bevel_crown: int
    final_target: float
    input_torque: float
    rules: DesignRules
    material: Material

    @property
    def centre_distance(self) -> float:
        return self.module * self.tooth_sum / 2.0

    @property
    def final_ratio(self) -> float:
        return self.drop.ratio * self.bevel_crown / self.bevel_pinion

    @property
    def gear_mass(self) -> float:
        return sum(p.mass for p in self.pairs)

    @property
    def cluster_length(self) -> float:
        """Axial length of the gear cluster, mm (faces, gaps and selectors)."""
        n = len(self.pairs)
        faces = sum(p.face for p in self.pairs)
        return faces + (n - 1) * self.rules.gap + math.ceil(n / 2) * self.rules.selector

    @property
    def max_ratio_error(self) -> float:
        return max(abs(p.ratio_error) for p in self.pairs)

    def table(self) -> str:
        lines = [
            "| Gear | Teeth | Ratio (target) | Error | Face | Bending | Contact |",
            "|---|---|---|---:|---:|---:|---:|",
        ]
        for p in (*self.pairs, self.drop):
            lines.append(
                f"| {p.label} | {p.z_driver}:{p.z_driven} | {p.ratio:.3f} ({p.target_ratio:.2f}) "
                f"| {100 * p.ratio_error:+.2f}% | {p.face:.1f} mm "
                f"| {p.bending_stress(self.rules):.0f} MPa "
                f"| {p.contact_stress(self.rules, self.material):.0f} MPa |"
            )
        return "\n".join(lines)


def _bevel_options() -> list[tuple[int, int]]:
    """Bevel pinion and crown wheel tooth counts with a 3.0 to 4.0 ratio."""
    return [(zp, zc) for zp in range(9, 15) for zc in range(28, 50) if 3.0 <= zc / zp <= 4.0]


def design_gearbox_layout(
    gearbox: Gearbox,
    engine: Engine,
    motor: Motor,
    material: Material = RACE_GEAR_STEEL,
    rules: DesignRules | None = None,
) -> GearboxDesign:
    """Most compact two-shaft gear set that gives ``gearbox``'s ratios at peak input torque."""
    rules = rules or DesignRules()
    torque = peak_input_torque(engine, motor)
    best: tuple[float, float, int, tuple[GearPair, ...]] | None = None
    for m in rules.modules:
        for n in rules.tooth_sums:
            pairs = []
            ok = True
            for i, r in enumerate(gearbox.ratios):
                try:
                    z1, z2 = best_teeth(r, n, rules.min_teeth)
                except ValueError:
                    ok = False
                    break
                if abs(z2 / z1 / r - 1.0) > rules.ratio_tolerance:
                    ok = False
                    break
                face = required_face(z1, z2, m, torque, rules, material)
                if face > rules.max_face or face > rules.max_face_to_diameter * m * min(z1, z2):
                    ok = False
                    break
                pairs.append(GearPair(str(i + 1), z1, z2, r, m, face, torque))
            if not ok:
                continue
            # Smallest centre distance first (a compact, light casing and a low output
            # shaft), then the lightest gears.
            score = m * n / 2.0 + 0.01 * sum(p.mass for p in pairs)
            if best is None or score < best[0]:
                best = (score, m, n, tuple(pairs))
    if best is None:
        raise ValueError("no design meets the rules; relax the limits")
    _, m, n, pairs = best

    # The drop gear carries output torque in first gear, so it is sized for that. The bevel
    # and drop tooth counts are chosen together to land closest to the final drive.
    out_torque = torque * max(gearbox.ratios)
    best_final = None
    for zp, zc in _bevel_options():
        drop_ratio = gearbox.final_drive * zp / zc
        if not 1.0 <= drop_ratio <= 2.0:
            continue
        for md in (m, m + 0.5, m + 1.0, m + 1.5, m + 2.0):
            for zsum in range(40, 90):
                try:
                    z1, z2 = best_teeth(drop_ratio, zsum, rules.min_teeth + 4)
                except ValueError:
                    continue
                face = required_face(z1, z2, md, out_torque, rules, material)
                if face > rules.max_face * 1.5:
                    continue
                cand = GearPair("drop", z1, z2, drop_ratio, md, face, out_torque)
                err = abs(cand.ratio * zc / zp / gearbox.final_drive - 1.0)
                key = (round(err, 4), cand.mass)
                if best_final is None or key < best_final[0]:
                    best_final = (key, cand, zp, zc)
    if best_final is None:
        raise ValueError("cannot size the drop gear")
    _, drop, zp, zc = best_final
    return GearboxDesign(m, n, pairs, drop, zp, zc, gearbox.final_drive, torque, rules, material)


def gear_profile(z: int, module: float, cx: float = 0.0, cy: float = 0.0, phase: float = 0.0):
    """Simplified tooth outline (trapezoidal teeth between root and tip circles), mm."""
    r = module * z / 2.0
    ra, rf = r + module, r - 1.25 * module
    pts = []
    w = 2 * math.pi / z
    for k in range(z):
        a0 = phase + w * k
        for frac, rad in ((0.0, rf), (0.15, rf), (0.3, ra), (0.5, ra), (0.65, rf)):
            pts.append((cx + rad * math.cos(a0 + frac * w), cy + rad * math.sin(a0 + frac * w)))
    return pts


def export_dxf(design: GearboxDesign, path) -> None:
    """Write the end-view gear profiles of every pair as a DXF (R12) drawing.

    Each pair goes on its own layer (``GEAR1`` ... ``GEAR8``, ``DROP``), input gear at
    ``(0, a)`` and output gear at ``(0, 0)``, so it opens in any CAD package for a
    detailed design. The teeth are simplified, not true involutes.
    """
    lines = ["0", "SECTION", "2", "ENTITIES"]
    for p in (*design.pairs, design.drop):
        layer = "DROP" if p.label == "drop" else f"GEAR{p.label}"
        a = (p.d_driver + p.d_driven) / 2.0
        ph1 = -math.pi / 2 - 0.4 * 2 * math.pi / p.z_driver
        ph2 = math.pi / 2 - 0.9 * 2 * math.pi / p.z_driven
        for z, cy, ph in ((p.z_driver, a, ph1), (p.z_driven, 0.0, ph2)):
            lines += ["0", "POLYLINE", "8", layer, "66", "1", "70", "1"]
            for x, y in gear_profile(z, p.module, 0.0, cy, ph):
                lines += ["0", "VERTEX", "8", layer, "10", f"{x:.4f}", "20", f"{y:.4f}"]
            lines += ["0", "SEQEND", "8", layer]
            lines += ["0", "CIRCLE", "8", layer, "10", "0.0", "20", f"{cy:.4f}", "40", "10.0"]
    lines += ["0", "ENDSEC", "0", "EOF"]
    with open(path, "w", encoding="ascii") as f:
        f.write("\n".join(lines) + "\n")
