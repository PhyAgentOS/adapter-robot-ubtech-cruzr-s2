# SPDX-License-Identifier: Apache-2.0
"""Forge 2 Gateway ToolEndpoint (`robot.ubtech_cruzr_s2`) backed by `CruzrS2Driver`."""

from __future__ import annotations

import asyncio
import math
import time
import uuid
from dataclasses import dataclass
from typing import Any

import pyarrow as pa
from forge_common import get_logger
from forge_msgs import JointCommand, LocomotionCommand, ToolMessage, ToolMessageSizeError
from forge_tool import (
    TOOL_ENDPOINT_PROTOCOL,
    ToolAccepted,
    ToolContext,
    ToolControlResponse,
    ToolEndpointDescriptor,
    ToolEndpointError,
    ToolEndpointHandler,
    ToolError,
    ToolEvent,
    ToolEventEmitter,
    ToolExecutionKey,
    ToolExecutionStatus,
    ToolOperationDescriptor,
    ToolProtocolError,
    ToolRequest,
    ToolResult,
    ToolResultResponse,
)
from forge_tool.dora import DoraEventSink, DoraToolEndpointBinding, tool_envelope_to_message, tool_message_to_envelope

from robots_ubtech_cruzr_s2.config import (
    CRUZR_S2_ACTUATOR_ORDER,
    CRUZR_S2_SPECS_MAP,
    CruzrS2NodeConfig,
)
from robots_ubtech_cruzr_s2.driver import CruzrS2Driver
from robots_ubtech_cruzr_s2.registration import GatewayLeaseAnnouncer

logger = get_logger(__name__)

ENDPOINT_ID = "robot.ubtech_cruzr_s2"
TOOL_INPUT_ID = "tool_in"
TOOL_OUTPUT_ID = "tool_out"
OP_READ_STATE = "read_state"
OP_MOVE_JOINTS = "move_joints"
OP_SET_BASE_TWIST = "set_base_twist"
OP_SET_GRIPPER = "set_gripper"

_EXECUTION_MESSAGE_TYPES = frozenset(
    ("tool.invoke.request", "tool.status.request", "tool.result.request", "tool.control.request")
)


def _err(code: str, message: str) -> ToolEndpointError:
    return ToolEndpointError(ToolError(code=code, message=message, retryable=False))


@dataclass
class _ActionRecord:
    key: ToolExecutionKey
    status: ToolExecutionStatus
    result: ToolResult


class CruzrS2ToolService:
    """Thread-safe synchronous action/query facade over `CruzrS2Driver`."""

    def __init__(self, driver: CruzrS2Driver) -> None:
        self.driver = driver
        self._records: dict[tuple[str, str], _ActionRecord] = {}
        self._pending_events: list[tuple[ToolEventEmitter, ToolEvent]] = []

    def _record_key(self, key: ToolExecutionKey) -> tuple[str, str]:
        return (key.endpoint_id, key.execution_id)

    def read_state(self) -> dict[str, Any]:
        st = self.driver.get_state()
        return {
            "model": "cruzr_s2_v1",
            "backend": self.driver.config.backend,
            "joint_count": len(st.name),
            "name": list(st.name),
            "position": [round(float(x), 5) for x in st.position],
            "velocity": [round(float(x), 5) for x in (st.velocity or [0.0] * len(st.name))],
            "output_enabled": bool(self.driver.config.output_enabled),
            "chassis_output_enabled": bool(self.driver.config.chassis_output_enabled),
        }

    def _finish_action(
        self,
        key: ToolExecutionKey,
        emitter: ToolEventEmitter,
        outputs: dict[str, Any],
    ) -> ToolAccepted:
        status = ToolExecutionStatus(
            execution_key=key,
            state="succeeded",
            progress=1.0,
            message="completed",
        )
        res = ToolResult(status="succeeded", outputs=outputs)
        self._records[self._record_key(key)] = _ActionRecord(key=key, status=status, result=res)
        self._pending_events.append(
            (
                emitter,
                ToolEvent(
                    type="tool.result.ready",
                    execution_key=key,
                    status="succeeded",
                    outputs=outputs,
                ),
            )
        )
        return ToolAccepted(execution_key=key, state="running", message="accepted")

    def execute_move_joints(
        self,
        key: ToolExecutionKey,
        emitter: ToolEventEmitter,
        targets: dict[str, float],
        steps: int,
    ) -> ToolAccepted:
        t0 = time.monotonic()
        if not self.driver.config.output_enabled:
            raise _err("CRUZR_OUTPUT_DISABLED", "Joint output is disabled in safety config")
        names = list(targets.keys())
        for n in names:
            if n not in CRUZR_S2_SPECS_MAP:
                raise _err("CRUZR_UNKNOWN_JOINT", f"Unknown joint: {n!r}")
        vals = [float(targets[n]) for n in names]
        if not all(math.isfinite(v) for v in vals):
            raise _err("CRUZR_INVALID_ARGUMENT", "All joint targets must be finite numbers")

        cmd = JointCommand(name=names, mode="position", position=vals)
        for _ in range(max(1, min(steps, 100))):
            self.driver.set_command(cmd)
            st = self.driver.get_state()
        by_name = dict(zip(st.name, st.position))
        achieved = {n: round(float(by_name[n]), 5) for n in names}
        return self._finish_action(
            key,
            emitter,
            {
                "targets": {n: round(float(v), 5) for n, v in targets.items()},
                "achieved": achieved,
                "elapsed_s": round(time.monotonic() - t0, 4),
            },
        )

    def execute_set_base_twist(
        self,
        key: ToolExecutionKey,
        emitter: ToolEventEmitter,
        vx: float,
        wz: float,
        steps: int,
    ) -> ToolAccepted:
        t0 = time.monotonic()
        if not self.driver.config.chassis_output_enabled:
            raise _err("CRUZR_CHASSIS_DISABLED", "Chassis locomotion output is disabled in safety config")
        cmd = LocomotionCommand(vx=float(vx), vy=0.0, wz=float(wz))
        for _ in range(max(1, min(steps, 50))):
            self.driver.set_locomotion_command(cmd)
            st = self.driver.get_state()
        return self._finish_action(
            key,
            emitter,
            {
                "vx_mps": round(float(vx), 4),
                "wz_rps": round(float(wz), 4),
                "wheel_positions_rad": [round(float(st.position[0]), 5), round(float(st.position[1]), 5)],
                "elapsed_s": round(time.monotonic() - t0, 4),
            },
        )

    def execute_set_gripper(
        self,
        key: ToolExecutionKey,
        emitter: ToolEventEmitter,
        side: str,
        opening_m: float,
    ) -> ToolAccepted:
        t0 = time.monotonic()
        if not self.driver.config.output_enabled:
            raise _err("CRUZR_OUTPUT_DISABLED", "Joint output is disabled in safety config")
        if side == "left":
            fingers = ["L_finger1_joint", "L_finger2_joint"]
        elif side == "right":
            fingers = ["R_finger1_joint", "R_finger2_joint"]
        else:
            fingers = ["L_finger1_joint", "L_finger2_joint", "R_finger1_joint", "R_finger2_joint"]
        slide = -max(0.0, min(0.038, float(opening_m)))
        cmd = JointCommand(name=fingers, mode="position", position=[slide] * len(fingers))
        for _ in range(15):
            self.driver.set_command(cmd)
            st = self.driver.get_state()
        by_name = dict(zip(st.name, st.position))
        return self._finish_action(
            key,
            emitter,
            {
                "side": side,
                "opening_m": round(abs(slide), 5),
                "finger_positions_m": {n: round(float(by_name[n]), 5) for n in fingers},
                "elapsed_s": round(time.monotonic() - t0, 4),
            },
        )

    def get_status(self, key: ToolExecutionKey) -> ToolExecutionStatus:
        rec = self._records.get(self._record_key(key))
        if rec is None:
            raise _err("CRUZR_EXECUTION_NOT_FOUND", f"Unknown execution_id {key.execution_id}")
        return rec.status

    def get_result(self, key: ToolExecutionKey) -> ToolResultResponse:
        rec = self._records.get(self._record_key(key))
        if rec is None:
            raise _err("CRUZR_EXECUTION_NOT_FOUND", f"Unknown execution_id {key.execution_id}")
        return ToolResultResponse(execution_key=key, result=rec.result)

    def cancel(self, key: ToolExecutionKey) -> ToolControlResponse:
        self.driver.stop()
        return ToolControlResponse(execution_key=key, accepted=True, state="cancelled", message="stopped")

    def drain_pending_events(self) -> list[tuple[ToolEventEmitter, ToolEvent]]:
        out = list(self._pending_events)
        self._pending_events.clear()
        return out


class _ReadStateQuery:
    def __init__(self, svc: CruzrS2ToolService) -> None:
        self._svc = svc

    async def query(self, request: ToolRequest, context: ToolContext) -> ToolResult:
        del request, context
        return ToolResult(status="succeeded", outputs=self._svc.read_state())


class _MoveJointsAction:
    def __init__(self, svc: CruzrS2ToolService) -> None:
        self._svc = svc

    async def start(self, request: ToolRequest, context: ToolContext, events: ToolEventEmitter) -> ToolAccepted:
        args = dict(request.arguments)
        targets = args.get("targets")
        if not isinstance(targets, dict) or not targets:
            raise _err("CRUZR_INVALID_ARGUMENT", "move_joints requires non-empty targets mapping")
        steps = int(args.get("steps", 20))
        return self._svc.execute_move_joints(context.execution_key, events, targets, steps)

    async def cancel(self, key: ToolExecutionKey, reason: str | None = None) -> ToolControlResponse:
        del reason
        return self._svc.cancel(key)

    async def status(self, key: ToolExecutionKey) -> ToolExecutionStatus:
        return self._svc.get_status(key)

    async def result(self, key: ToolExecutionKey) -> ToolResultResponse:
        return self._svc.get_result(key)


class _SetBaseTwistAction:
    def __init__(self, svc: CruzrS2ToolService) -> None:
        self._svc = svc

    async def start(self, request: ToolRequest, context: ToolContext, events: ToolEventEmitter) -> ToolAccepted:
        args = dict(request.arguments)
        vx = float(args.get("vx_mps", 0.0))
        wz = float(args.get("wz_rps", 0.0))
        steps = int(args.get("steps", 10))
        return self._svc.execute_set_base_twist(context.execution_key, events, vx, wz, steps)

    async def cancel(self, key: ToolExecutionKey, reason: str | None = None) -> ToolControlResponse:
        del reason
        return self._svc.cancel(key)

    async def status(self, key: ToolExecutionKey) -> ToolExecutionStatus:
        return self._svc.get_status(key)

    async def result(self, key: ToolExecutionKey) -> ToolResultResponse:
        return self._svc.get_result(key)


class _SetGripperAction:
    def __init__(self, svc: CruzrS2ToolService) -> None:
        self._svc = svc

    async def start(self, request: ToolRequest, context: ToolContext, events: ToolEventEmitter) -> ToolAccepted:
        args = dict(request.arguments)
        side = str(args.get("side", "both"))
        if side not in {"left", "right", "both"}:
            raise _err("CRUZR_INVALID_ARGUMENT", "side must be 'left', 'right', or 'both'")
        opening_m = float(args.get("opening_m", 0.035))
        return self._svc.execute_set_gripper(context.execution_key, events, side, opening_m)

    async def cancel(self, key: ToolExecutionKey, reason: str | None = None) -> ToolControlResponse:
        del reason
        return self._svc.cancel(key)

    async def status(self, key: ToolExecutionKey) -> ToolExecutionStatus:
        return self._svc.get_status(key)

    async def result(self, key: ToolExecutionKey) -> ToolResultResponse:
        return self._svc.get_result(key)


def create_cruzr_binding(
    service: CruzrS2ToolService,
    *,
    endpoint_id: str = ENDPOINT_ID,
    endpoint_instance_id: str | None = None,
    event_sink: DoraEventSink | None = None,
) -> DoraToolEndpointBinding:
    descriptor = ToolEndpointDescriptor(
        protocol_version=TOOL_ENDPOINT_PROTOCOL,
        endpoint_id=endpoint_id,
        operations=(
            ToolOperationDescriptor(name=OP_READ_STATE, semantics="query", cancellable=False, stoppable=False, status_supported=False, max_concurrency=1),
            ToolOperationDescriptor(name=OP_MOVE_JOINTS, semantics="action", cancellable=True, stoppable=False, status_supported=True, max_concurrency=1),
            ToolOperationDescriptor(name=OP_SET_BASE_TWIST, semantics="action", cancellable=True, stoppable=False, status_supported=True, max_concurrency=1),
            ToolOperationDescriptor(name=OP_SET_GRIPPER, semantics="action", cancellable=False, stoppable=False, status_supported=True, max_concurrency=1),
        ),
    )
    handler = ToolEndpointHandler(
        descriptor,
        endpoint_instance_id=endpoint_instance_id or str(uuid.uuid4()),
        operations={
            OP_READ_STATE: _ReadStateQuery(service),
            OP_MOVE_JOINTS: _MoveJointsAction(service),
            OP_SET_BASE_TWIST: _SetBaseTwistAction(service),
            OP_SET_GRIPPER: _SetGripperAction(service),
        },
    )
    return DoraToolEndpointBinding(handler, event_sink=event_sink)


def run_tool_endpoint_node(config: CruzrS2NodeConfig, endpoint_id: str = ENDPOINT_ID) -> int:
    from dora import Node

    driver = CruzrS2Driver(config=config, auto_connect=True)
    service = CruzrS2ToolService(driver)
    node = Node()
    runner = asyncio.Runner()
    instance_id = str(uuid.uuid4())
    last_lease_state: str | None = None

    async def _send_batch(batch: pa.RecordBatch) -> None:
        node.send_output(TOOL_OUTPUT_ID, batch)

    binding = create_cruzr_binding(
        service,
        endpoint_id=endpoint_id,
        endpoint_instance_id=instance_id,
        event_sink=_send_batch,
    )
    announcer = GatewayLeaseAnnouncer(
        binding.handler.descriptor,
        endpoint_instance_id=instance_id,
    )

    def _send_envelope(env: Any) -> None:
        msg = tool_envelope_to_message(env, max_message_bytes=binding.max_message_bytes)
        node.send_output(TOOL_OUTPUT_ID, msg.to_arrow())

    logger.info(
        "[robots_ubtech_cruzr_s2] ToolEndpoint started endpoint=%s backend=%s dof=%d",
        endpoint_id,
        config.backend,
        len(CRUZR_S2_ACTUATOR_ORDER),
    )
    try:
        for event in node:
            etype = event["type"]
            if etype in {"STOP", "ERROR", "CLOSE"}:
                break
            if etype != "INPUT":
                continue
            eid = event["id"]
            if eid == "tick":
                now = time.monotonic()
                req = announcer.poll(now)
                if req is not None:
                    try:
                        _send_envelope(req)
                    except Exception as exc:
                        announcer.send_failed(req, now=now, error=exc)
                for emitter, ev in service.drain_pending_events():
                    runner.run(emitter.emit(ev))
            elif eid == TOOL_INPUT_ID:
                try:
                    msg = ToolMessage.from_arrow(event["value"], max_payload_json_bytes=binding.max_message_bytes)
                except (ToolMessageSizeError, TypeError, ValueError):
                    continue
                if msg.message_type == "endpoint.registry.response":
                    env = tool_message_to_envelope(msg, max_message_bytes=binding.max_message_bytes)
                    if announcer.handle_response(env, now=time.monotonic()):
                        if announcer.state != last_lease_state:
                            last_lease_state = announcer.state
                            logger.info("[robots_ubtech_cruzr_s2] gateway lease state=%s", last_lease_state)
                elif msg.message_type in _EXECUTION_MESSAGE_TYPES:
                    try:
                        batches = runner.run(binding.dispatch_input(event["value"]))
                    except ToolProtocolError:
                        continue
                    for b in batches:
                        node.send_output(TOOL_OUTPUT_ID, b)
    finally:
        req = announcer.stop(time.monotonic())
        if req is not None:
            try:
                _send_envelope(req)
            except Exception:
                pass
        driver.disconnect()
        runner.close()
    return 0
