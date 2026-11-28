"""Small validation helpers for Webots robot devices."""

from typing import Optional, Protocol, TypeVar


class NamedDevice(Protocol):
    def getName(self) -> str:
        ...


DeviceType = TypeVar("DeviceType", bound=NamedDevice, covariant=True)


class DeviceLookup(Protocol[DeviceType]):
    def getDevice(self, name: str) -> Optional[DeviceType]:
        ...

    def getNumberOfDevices(self) -> int:
        ...

    def getDeviceByIndex(self, index: int) -> DeviceType:
        ...


def require_device(robot: DeviceLookup[DeviceType], name: str) -> DeviceType:
    """Return a required device or raise an actionable startup error."""
    device = robot.getDevice(name)
    if device is None:
        raise RuntimeError(f"Required Webots device {name!r} was not found")
    return device


def count_device_instances(robot: DeviceLookup[DeviceType], name: str) -> int:
    """Count device nodes with a given name in the robot configuration."""
    return sum(
        robot.getDeviceByIndex(index).getName() == name
        for index in range(robot.getNumberOfDevices())
    )
