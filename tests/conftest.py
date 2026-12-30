"""The simulated robot, and an engine that hosts components with a client of it."""

from __future__ import annotations

import asyncio
import json
from collections.abc import AsyncIterator, Awaitable, Callable, Mapping
from dataclasses import dataclass, field
from typing import Any

import pytest
from openrois.components.core import Component
from openrois.engine import Engine, Session
from openrois.interfaces.catalog import METHODS_BY_NAME
from pydantic import BaseModel

from openrois_adapter_rosbridge.components import RosbridgeConnection
from openrois_adapter_rosbridge.simulated_robot import SimulatedRobot


@pytest.fixture
async def simulated_robot() -> AsyncIterator[SimulatedRobot]:
    """A simulated robot at ``simulated_robot.address``, fast and with an impatient watchdog."""
    async with SimulatedRobot(speed=10.0, watchdog_timeout=0.5) as robot:
        yield robot


def connection_to(simulated: SimulatedRobot, **settings: Any) -> RosbridgeConnection:
    """A connection with short durations."""
    options: dict[str, Any] = {"timeout": 1.0, "retry": 0.05, "lost_after": 1.0}
    options.update(settings)
    return RosbridgeConnection(simulated.address, **options)


async def wait_for(condition: Callable[[], object], timeout: float = 3.0) -> None:
    async with asyncio.timeout(timeout):
        while not condition():
            await asyncio.sleep(0.01)


@dataclass
class Host:
    """A started engine with components, and a connected client that bound them."""

    engine: Engine
    refs: dict[str, str]
    notifications: list[tuple[str, dict[str, Any]]] = field(default_factory=list)
    session: Session | None = None

    async def connect(self) -> None:
        """Open a session as a service application, and bind each component it commands."""

        def notify(method: str, params: BaseModel) -> None:
            self.notifications.append((method, params.model_dump(mode="json")))

        self.session = self.engine.open_session(notify)
        connected = await self.call("rois.system.connect")
        assert connected["return_code"] == "OK", connected
        for ref in self.refs.values():
            bound = await self.call("rois.command.bind", component_ref=ref)
            assert bound["return_code"] == "OK", bound

    async def call(self, method: str, **params: Any) -> dict[str, Any]:
        assert self.session is not None
        model = METHODS_BY_NAME[method].params.model_validate(params)
        result = await self.engine.handle(self.session, method, model)
        dumped: dict[str, Any] = result.model_dump(mode="json")
        return dumped

    async def completed(self, command_id: str, timeout: float = 5.0) -> str:
        """Wait for the completion of a command and return its status."""
        async with asyncio.timeout(timeout):
            while True:
                for method, params in self.notifications:
                    if method == "rois.command.completed" and params["command_id"] == command_id:
                        status: str = params["status"]
                        return status
                await asyncio.sleep(0.005)

    async def execute(self, name: str, command_type: str) -> str:
        """Run a command on a component, and return the command id the engine assigned."""
        unit = {"component_ref": self.refs[name], "command_type": command_type}
        result = await self.call("rois.command.execute", command_unit_list=[unit])
        assert result["return_code"] == "OK", result
        [assigned] = result["command_unit_list"]
        command_id: str = assigned["command_id"]
        return command_id

    async def run(self, name: str, command_type: str) -> str:
        """Run a command on a component until it ends, and return its status."""
        return await self.completed(await self.execute(name, command_type))

    async def set(self, name: str, **values: object) -> str:
        """Set parameters, and return the status of the change, or BAD_PARAMETER."""
        parameters = [
            {"name": k, "data_type_ref": "", "value": v if isinstance(v, str) else json.dumps(v)}
            for k, v in values.items()
        ]
        result = await self.call(
            "rois.command.set_parameter", component_ref=self.refs[name], parameters=parameters
        )
        if result["return_code"] == "BAD_PARAMETER":
            return "BAD_PARAMETER"
        assert result["return_code"] == "OK", result
        return await self.completed(result["command_id"])

    async def query(self, name: str, query_type: str) -> dict[str, str]:
        """The results of a query by name, or nothing when the engine refused it."""
        condition = f"component_ref = '{self.refs[name]}'"
        result = await self.call("rois.query.query", query_type=query_type, condition=condition)
        if result["return_code"] != "OK":
            return {}
        return {r["name"]: r["value"] for r in result["results"]}

    async def status(self, name: str) -> str:
        """What component_status reports for a component."""
        return (await self.query(name, "component_status"))["status"]

    async def ready(self, name: str) -> None:
        """Wait until the component reports READY."""
        async with asyncio.timeout(3.0):
            while await self.status(name) != "READY":
                await asyncio.sleep(0.01)

    async def subscribe(self, name: str, event_type: str) -> None:
        condition = f"component_ref = '{self.refs[name]}'"
        result = await self.call("rois.event.subscribe", event_type=event_type, condition=condition)
        assert result["return_code"] == "OK", result

    def events(self) -> list[dict[str, str]]:
        """The results of every event sent so far, by name."""
        return [
            {r["name"]: r["value"] for r in params["results"]}
            for method, params in self.notifications
            if method == "rois.event.notify_event"
        ]


type Hosting = Callable[[Mapping[str, Component]], Awaitable[Host]]


@pytest.fixture
async def host() -> AsyncIterator[Hosting]:
    """Host components in a started engine. The engines stop after the test."""
    engines: list[Engine] = []

    async def start(components: Mapping[str, Component]) -> Host:
        engine = Engine("robot")
        refs = {name: engine.add_component(name, c) for name, c in components.items()}
        await engine.start()
        engines.append(engine)
        hosted = Host(engine, refs)
        await hosted.connect()
        return hosted

    yield start
    for engine in engines:
        await engine.stop()
