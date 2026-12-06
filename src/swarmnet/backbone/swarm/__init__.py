"""Swarm coordination (B2): membership, leader election, sector allocation, guidance.

Later: richer task allocation (TaskRequests from extensions), formations,
Byzantine-tolerant agreement, partition handling.
"""

from .guidance import Guidance, lawnmower
from .membership import Membership
from .tasking import Tasking

__all__ = ["Guidance", "Membership", "Tasking", "lawnmower"]
