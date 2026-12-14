"""Locate this package's *source* folder for the workspace it was built in.

Several copies of tb3_predictive_nav can live side by side (e.g. ~/turtlebot3_ws and
~/turtlebot3_ws_test2). Maps, goals and results must be read/written in the copy that is
actually running, never a hard-coded ~/turtlebot3_ws path.
"""

from pathlib import Path

PKG = 'tb3_predictive_nav'


def pkg_src_dir() -> Path:
    """<ws>/src/tb3_predictive_nav of the workspace whose install/ is sourced."""
    try:
        from ament_index_python.packages import get_package_share_directory
        share = Path(get_package_share_directory(PKG)).resolve()
        # <ws>/install/tb3_predictive_nav/share/tb3_predictive_nav -> <ws>
        candidate = share.parents[3] / 'src' / PKG
        if candidate.is_dir():
            return candidate
    except Exception:  # noqa: BLE001  (not built / not sourced: fall back to file location)
        pass
    return Path(__file__).resolve().parent.parent
