"""SwarmNet: resilient drone swarm backbone with pluggable sensing extensions.

Package layers (enforced by tests/test_architecture.py):

    contracts   versioned message schemas, topics and the extension contract
    backbone    navigation, swarm coordination, comms, platform services
    extensions  sensing missions; depend on ``contracts`` only
    sim         simulation and test harness; drives the backbone
"""

__version__ = "0.0.1"
