"""Public entry point for the observed-costmap Keepout Filter adapter.

The old in-memory-only REGISTERED success has been removed. JSONL persistence
and scenarios 1..4 CLEARED release are connected. Scenario 5 administrative
release and real Nav2 verification remain deployment blockers.
"""

from unity_navigation.keepout_filter_adapter import (
    KeepoutFilterAdapter as NavigationAdapter, main,
)

IMPLEMENTATION_STATUS = 'implemented_build_verified'
__all__ = ['NavigationAdapter', 'main']


if __name__ == '__main__':
    main()
