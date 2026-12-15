# SPDX-License-Identifier: Apache-2.0
"""PhyAgentOS Forge 2 full-body robot adapter for UBTECH Cruzr S2."""

from robots_ubtech_cruzr_s2.config import (
    CRUZR_S2_ACTUATOR_ORDER,
    CRUZR_S2_JOINT_SPECS,
    CruzrS2NodeConfig,
    load_config,
)
from robots_ubtech_cruzr_s2.driver import CruzrS2Driver

__version__ = "2.0.0"

__all__ = [
    "__version__",
    "CRUZR_S2_ACTUATOR_ORDER",
    "CRUZR_S2_JOINT_SPECS",
    "CruzrS2Driver",
    "CruzrS2NodeConfig",
    "load_config",
]
