"""Ground segment: drone management and command & control.

Depends on ``contracts`` and the backbone's platform/comms services (it is a node
on the mesh too). It never imports an extension: ground-side extensions are
loaded by name into its runtime, exactly like on a drone.
"""

from .station import FleetEntry, GroundStation

__all__ = ["FleetEntry", "GroundStation"]
