"""Live hardware communication interfaces for INN System."""

from .gateway import HardwareProtocolError, TCPHardwareGateway

__all__ = ["HardwareProtocolError", "TCPHardwareGateway"]
