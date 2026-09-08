"""Planned unity_robot_ui; no ROS nodes or side effects on import.

See this package's README.md and config/development_plan.yaml.
"""

IMPLEMENTATION_STATUS = 'planned'


def main(args=None):
    """Refuse execution until the documented component is implemented."""
    raise NotImplementedError(
        'unity_robot_ui is a non-executable scaffold; '
        'see docs/12_SYSTEM_SKELETON.md.')
