"""Simulated force sensors: ``Embodiment.force_sensors`` as MuJoCo sites and sensors.

:func:`add_force_sensors` adds, before the model compiles, a site and sensors
for every declared sensor the simulation can give:

- ``kind: wrench`` with a ``link``: a site on that body at ``pos`` / ``quat`` and
  a MuJoCo ``force`` + ``torque`` pair. MuJoCo measures what the body's parent
  exerts on the body's subtree; hiRobot reports the opposite, what the subtree
  (the tool and whatever it touches) exerts on the sensor, as a real F/T sensor
  does. So the reading includes the subtree's weight: a 2 kg tool hanging
  still reads about ``fz = -19.6`` N in a frame whose z points up. Subtract a
  reading taken without contact (a tare) for the contact force alone.
- ``kind: tactile`` with ``sim`` sites: one sphere site and ``touch`` sensor
  per entry, in order. A ``touch`` sums the normal force (N) of the contacts
  of its site's body that fall inside the sphere.

A sensor the simulation cannot give (a wrench without ``link``, a tactile
array without ``sim``) is left out: the simulated robot does not fill it.

:class:`ForceReader` finds those sensors in the compiled model and fills
``Observation.wrench`` / ``Observation.tactile``.
"""

from __future__ import annotations

from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy as np

#: Prefix of every site and sensor added here (after the body's own prefix).
PREFIX = "hirobot_fs_"


def simulated(sensors: Sequence[Any]) -> List[Any]:
    """The sensors of ``sensors`` the simulation can give (see the module docstring)."""
    return [f for f in sensors if (f.kind == "wrench" and f.link is not None)
            or (f.kind == "tactile" and f.sim)]


def _wxyz(q: Sequence[float]) -> List[float]:
    return [float(q[3]), float(q[0]), float(q[1]), float(q[2])]


def add_force_sensors(mj: Any, spec: Any, sensors: Sequence[Any], prefix: str = "",
                      where: str = "the model") -> None:
    """Add sites and sensors for ``sensors`` to ``spec`` (an ``MjSpec``, not compiled yet).

    ``prefix`` is the body's prefix in a shared world (``left/``): the sensors'
    links already carry it, the added names get it too.
    """
    for f in simulated(sensors):
        base = f"{prefix}{PREFIX}{f.name}"
        if f.kind == "wrench":
            body = spec.body(f.link)
            if body is None:
                raise ValueError(f"force sensor {f.name!r}: link {f.link!r} is not a body of "
                                 f"{where}")
            body.add_site(name=base, pos=list(f.pos), quat=_wxyz(f.quat), size=[0.005, 0, 0])
            for kind, suffix in ((mj.mjtSensor.mjSENS_FORCE, "force"),
                                 (mj.mjtSensor.mjSENS_TORQUE, "torque")):
                spec.add_sensor(name=f"{base}/{suffix}", type=kind, objname=base,
                                objtype=mj.mjtObj.mjOBJ_SITE)
            continue
        for i, site in enumerate(f.sim):
            body = spec.body(site.link)
            if body is None:
                raise ValueError(f"force sensor {f.name!r}: sim site {i} link {site.link!r} is "
                                 f"not a body of {where}")
            name = f"{base}/{i}"
            body.add_site(name=name, pos=list(site.pos), size=[float(site.radius), 0, 0],
                          type=mj.mjtGeom.mjGEOM_SPHERE, rgba=[0.2, 0.6, 1.0, 0.3])
            spec.add_sensor(name=name, type=mj.mjtSensor.mjSENS_TOUCH, objname=name,
                            objtype=mj.mjtObj.mjOBJ_SITE)


class ForceReader:
    """Readings of the sensors :func:`add_force_sensors` added, from a compiled model."""

    def __init__(self, mj: Any, model: Any, sensors: Sequence[Any], prefix: str = "",
                 root: int = 0) -> None:
        #: (name, site id, force adr, torque adr, in base frame)
        self._wrench: List[Tuple[str, int, int, int, bool]] = []
        self._tactile: List[Tuple[str, List[int]]] = []
        self._root = root

        def adr(name: str) -> int:
            sid = mj.mj_name2id(model, mj.mjtObj.mjOBJ_SENSOR, name)
            if sid < 0:
                raise ValueError(f"sensor {name!r} is not in the model")
            return int(model.sensor_adr[sid])

        for f in simulated(sensors):
            base = f"{prefix}{PREFIX}{f.name}"
            if f.kind == "wrench":
                site = mj.mj_name2id(model, mj.mjtObj.mjOBJ_SITE, base)
                self._wrench.append((f.name, int(site), adr(f"{base}/force"),
                                     adr(f"{base}/torque"), f.reference == "base"))
            else:
                self._tactile.append((f.name, [adr(f"{base}/{i}") for i in range(len(f.sim))]))

    @property
    def names(self) -> List[str]:
        return [w[0] for w in self._wrench] + [t[0] for t in self._tactile]

    def read(self, data: Any) -> Tuple[Dict[str, np.ndarray], Dict[str, np.ndarray]]:
        """``(wrench, tactile)`` from ``data`` (sensordata of the last step)."""
        wrench: Dict[str, np.ndarray] = {}
        for name, site, fa, ta, in_base in self._wrench:
            # MuJoCo: parent on subtree, in the site frame. Reported: subtree on sensor.
            w = -np.concatenate([data.sensordata[fa:fa + 3], data.sensordata[ta:ta + 3]])
            if in_base:
                rot = data.xmat[self._root].reshape(3, 3).T @ data.site_xmat[site].reshape(3, 3)
                w = np.concatenate([rot @ w[:3], rot @ w[3:]])
            wrench[name] = w.astype(np.float64)
        tactile = {name: np.asarray(data.sensordata[adrs], dtype=np.float32)
                   for name, adrs in self._tactile}
        return wrench, tactile


def reader(mj: Any, model: Any, sensors: Sequence[Any], prefix: str = "",
           root: int = 0) -> Optional[ForceReader]:
    """A :class:`ForceReader`, or ``None`` when no sensor is simulated."""
    if not simulated(sensors):
        return None
    return ForceReader(mj, model, sensors, prefix, root)


__all__ = ["ForceReader", "PREFIX", "add_force_sensors", "reader", "simulated"]
