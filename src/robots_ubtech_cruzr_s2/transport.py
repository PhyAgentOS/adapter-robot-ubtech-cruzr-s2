# SPDX-License-Identifier: Apache-2.0
"""Transport backends for UBTECH Cruzr S2 (Mock, in-process MuJoCo, and TCP JSON Bridge)."""

from __future__ import annotations

import json
import socket
import threading
from dataclasses import dataclass
from pathlib import Path
from typing import Mapping, Protocol

from robots_ubtech_cruzr_s2.config import (
    CRUZR_S2_ACTUATOR_ORDER,
    CRUZR_S2_STANDBY_POSE,
)
from robots_ubtech_cruzr_s2.safety import compute_differential_wheel_rates


@dataclass
class RobotStateSnapshot:
    positions: dict[str, float]
    velocities: dict[str, float]
    efforts: dict[str, float]
    connected: bool = True
    estop_active: bool = False


class CruzrS2Transport(Protocol):
    def connect(self) -> None: ...
    def disconnect(self) -> None: ...
    def read_state(self) -> RobotStateSnapshot: ...
    def send_joint_positions(self, targets: Mapping[str, float]) -> None: ...
    def send_base_twist(self, vx: float, vy: float, wz: float) -> None: ...
    def stop(self) -> None: ...


class MockCruzrS2Transport:
    """Deterministic in-memory 26-DOF full-body simulator for offline CI and Dora tests."""

    def __init__(self, dt: float = 0.02) -> None:
        self._dt = dt
        self._connected = False
        self._estop = False
        self._pos = dict(CRUZR_S2_STANDBY_POSE)
        self._vel = {n: 0.0 for n in CRUZR_S2_ACTUATOR_ORDER}
        self._eff = {n: 0.0 for n in CRUZR_S2_ACTUATOR_ORDER}
        self._lock = threading.Lock()

    def connect(self) -> None:
        with self._lock:
            self._connected = True
            self._estop = False

    def disconnect(self) -> None:
        with self._lock:
            self._connected = False

    def read_state(self) -> RobotStateSnapshot:
        with self._lock:
            if not self._connected:
                raise RuntimeError("MockCruzrS2Transport is not connected")
            return RobotStateSnapshot(
                positions=dict(self._pos),
                velocities=dict(self._vel),
                efforts=dict(self._eff),
                connected=self._connected,
                estop_active=self._estop,
            )

    def send_joint_positions(self, targets: Mapping[str, float]) -> None:
        with self._lock:
            if not self._connected:
                raise RuntimeError("MockCruzrS2Transport is not connected")
            if self._estop:
                raise RuntimeError("Emergency stop is latched")
            for name, val in targets.items():
                if name in self._pos:
                    prev = self._pos[name]
                    self._pos[name] = float(val)
                    self._vel[name] = (float(val) - prev) / max(self._dt, 1e-4)

    def send_base_twist(self, vx: float, vy: float, wz: float) -> None:
        del vy  # Cruzr S2 differential drive is non-holonomic
        omega_l, omega_r = compute_differential_wheel_rates(vx, wz)
        with self._lock:
            if not self._connected:
                raise RuntimeError("MockCruzrS2Transport is not connected")
            if self._estop:
                raise RuntimeError("Emergency stop is latched")
            self._vel["driving_wheel_left_joint"] = omega_l
            self._vel["driving_wheel_right_joint"] = omega_r
            self._pos["driving_wheel_left_joint"] += omega_l * self._dt
            self._pos["driving_wheel_right_joint"] += omega_r * self._dt

    def stop(self) -> None:
        with self._lock:
            self._estop = True
            for n in self._vel:
                self._vel[n] = 0.0


class MujocoCruzrS2Transport:
    """In-process MuJoCo physics transport executing all 26 actuators in `cruzr_s2.xml`."""

    def __init__(self, mjcf_path: Path, dt: float = 0.02) -> None:
        self._mjcf_path = Path(mjcf_path)
        self._dt = dt
        self._model = None
        self._data = None
        self._jnt_qpos_adr: dict[str, int] = {}
        self._jnt_dof_adr: dict[str, int] = {}
        self._act_idx: dict[str, int] = {}
        self._estop = False
        self._lock = threading.Lock()

    def connect(self) -> None:
        import mujoco

        with self._lock:
            self._model = mujoco.MjModel.from_xml_path(str(self._mjcf_path))
            self._data = mujoco.MjData(self._model)
            for jname in CRUZR_S2_ACTUATOR_ORDER:
                jid = mujoco.mj_name2id(self._model, mujoco.mjtObj.mjOBJ_JOINT, jname)
                if jid < 0:
                    raise RuntimeError(f"Joint {jname!r} missing from {self._mjcf_path}")
                self._jnt_qpos_adr[jname] = int(self._model.jnt_qposadr[jid])
                self._jnt_dof_adr[jname] = int(self._model.jnt_dofadr[jid])
            for aid in range(self._model.nu):
                trnid = int(self._model.actuator_trnid[aid, 0])
                jname = mujoco.mj_id2name(self._model, mujoco.mjtObj.mjOBJ_JOINT, trnid)
                if jname in self._jnt_qpos_adr:
                    self._act_idx[jname] = aid
            # Initialize to standby pose
            for jname, val in CRUZR_S2_STANDBY_POSE.items():
                self._data.qpos[self._jnt_qpos_adr[jname]] = val
                if jname in self._act_idx:
                    self._data.ctrl[self._act_idx[jname]] = val
            mujoco.mj_forward(self._model, self._data)
            self._estop = False

    def disconnect(self) -> None:
        with self._lock:
            self._model = None
            self._data = None

    def _step_unlocked(self) -> None:
        import mujoco

        assert self._model is not None and self._data is not None
        n_sub = max(1, int(round(self._dt / float(self._model.opt.timestep))))
        for _ in range(n_sub):
            mujoco.mj_step(self._model, self._data)

    def read_state(self) -> RobotStateSnapshot:
        with self._lock:
            if self._model is None or self._data is None:
                raise RuntimeError("MujocoCruzrS2Transport is not connected")
            self._step_unlocked()
            pos = {n: float(self._data.qpos[self._jnt_qpos_adr[n]]) for n in CRUZR_S2_ACTUATOR_ORDER}
            vel = {n: float(self._data.qvel[self._jnt_dof_adr[n]]) for n in CRUZR_S2_ACTUATOR_ORDER}
            eff = {
                n: float(self._data.actuator_force[self._act_idx[n]]) if n in self._act_idx else 0.0
                for n in CRUZR_S2_ACTUATOR_ORDER
            }
            return RobotStateSnapshot(pos, vel, eff, connected=True, estop_active=self._estop)

    def send_joint_positions(self, targets: Mapping[str, float]) -> None:
        with self._lock:
            if self._model is None or self._data is None:
                raise RuntimeError("MujocoCruzrS2Transport is not connected")
            if self._estop:
                raise RuntimeError("Emergency stop is latched")
            for n, val in targets.items():
                if n in self._act_idx:
                    self._data.ctrl[self._act_idx[n]] = float(val)

    def send_base_twist(self, vx: float, vy: float, wz: float) -> None:
        del vy
        omega_l, omega_r = compute_differential_wheel_rates(vx, wz)
        with self._lock:
            if self._model is None or self._data is None:
                raise RuntimeError("MujocoCruzrS2Transport is not connected")
            if self._estop:
                raise RuntimeError("Emergency stop is latched")
            for jname, omega in (("driving_wheel_left_joint", omega_l), ("driving_wheel_right_joint", omega_r)):
                aid = self._act_idx[jname]
                cur_q = float(self._data.qpos[self._jnt_qpos_adr[jname]])
                self._data.ctrl[aid] = cur_q + omega * self._dt

    def stop(self) -> None:
        with self._lock:
            self._estop = True
            if self._data is not None:
                for n, aid in self._act_idx.items():
                    self._data.ctrl[aid] = float(self._data.qpos[self._jnt_qpos_adr[n]])


class BridgeCruzrS2Transport:
    """Line-delimited TCP JSON bridge client for future real UBTECH Cruzr S2 hardware."""

    def __init__(self, host: str, port: int, timeout_sec: float = 2.0) -> None:
        self._host = host
        self._port = int(port)
        self._timeout = float(timeout_sec)
        self._sock: socket.socket | None = None
        self._lock = threading.Lock()

    def connect(self) -> None:
        with self._lock:
            if self._sock is not None:
                return
            self._sock = socket.create_connection((self._host, self._port), timeout=self._timeout)
            self._sock.settimeout(self._timeout)

    def disconnect(self) -> None:
        with self._lock:
            if self._sock is not None:
                try:
                    self._sock.close()
                finally:
                    self._sock = None

    def _rpc(self, payload: dict) -> dict:
        with self._lock:
            if self._sock is None:
                raise RuntimeError("BridgeCruzrS2Transport is not connected")
            raw = (json.dumps(payload, separators=(",", ":")) + "\n").encode("utf-8")
            self._sock.sendall(raw)
            buf = b""
            while b"\n" not in buf:
                chunk = self._sock.recv(65536)
                if not chunk:
                    raise ConnectionError("Cruzr S2 bridge closed connection")
                buf += chunk
            line = buf.split(b"\n", 1)[0].decode("utf-8")
            resp = json.loads(line)
            if not resp.get("ok", True):
                raise RuntimeError(f"Cruzr S2 bridge error: {resp.get('error', 'unknown')}")
            return resp

    def read_state(self) -> RobotStateSnapshot:
        resp = self._rpc({"op": "read_state"})
        return RobotStateSnapshot(
            positions={k: float(v) for k, v in resp.get("positions", {}).items()},
            velocities={k: float(v) for k, v in resp.get("velocities", {}).items()},
            efforts={k: float(v) for k, v in resp.get("efforts", {}).items()},
            connected=True,
            estop_active=bool(resp.get("estop_active", False)),
        )

    def send_joint_positions(self, targets: Mapping[str, float]) -> None:
        self._rpc({"op": "set_joints", "positions": {k: float(v) for k, v in targets.items()}})

    def send_base_twist(self, vx: float, vy: float, wz: float) -> None:
        self._rpc({"op": "set_twist", "vx": float(vx), "vy": float(vy), "wz": float(wz)})

    def stop(self) -> None:
        try:
            self._rpc({"op": "stop"})
        except Exception:
            pass
