"""String-level contract pinning the MINCO smoother -> MPC controller topic pair.

The MPC controller receives the smoother topic from the
``minco_trajectory_topic`` parameter. The smoother publishes on the private
topic ``~/minco_polynomial_trajectory``
(``minco_smoother.cpp``), which ROS 2 resolves against the node name. The node
name ``smoother_server`` is assigned by ``navigation_launch.py`` — and that
name is a load-bearing contract shared with costmap/behavior config.

The default parameter keeps the existing single-namespace wire while allowing
the same graph to run under a namespace.

Pinned pieces:

  * publisher side -- ``~/minco_polynomial_trajectory`` in
    ``pb_minco_smoother/src/minco_smoother.cpp``
  * subscriber side -- configurable ``minco_trajectory_topic`` in
    ``hero_mpc_controller/src/hero_mpc_controller.cpp``
  * launch side -- the nav2_smoother node is named ``smoother_server`` in
    ``hero2025_nav_bringup/launch/navigation_launch.py`` (both the plain Node
    and the ComposableNode branch), which is what makes ``~/...`` resolve to
    the absolute topic the subscriber hardcodes.

Deliberately NOT checked here (out of scope by plan): plan-vs-trajectory goal
consistency, message payload semantics.
"""

from __future__ import annotations

import re
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]

SMOOTHER_SRC = (
    REPO / "navigation" / "pb_minco_smoother" / "src" / "minco_smoother.cpp"
)
CONTROLLER_SRC = (
    REPO
    / "navigation"
    / "hero_mpc_controller"
    / "src"
    / "hero_mpc_controller.cpp"
)
NAVIGATION_LAUNCH = (
    REPO
    / "navigation"
    / "hero2025_nav_bringup"
    / "launch"
    / "navigation_launch.py"
)

TOPIC_LEAF = "minco_polynomial_trajectory"
SMOOTHER_NODE_NAME = "smoother_server"
RESOLVED_TOPIC = f"/{SMOOTHER_NODE_NAME}/{TOPIC_LEAF}"


def _read(path: Path) -> str:
    assert path.is_file(), f"contract source missing: {path}"
    return path.read_text(encoding="utf-8")


def test_smoother_publishes_private_minco_topic() -> None:
    """Publisher side: smoother advertises ~/minco_polynomial_trajectory."""
    src = _read(SMOOTHER_SRC)
    assert f'"~/{TOPIC_LEAF}"' in src, (
        f"pb_minco_smoother no longer publishes '~/{TOPIC_LEAF}'. If the topic "
        "was renamed, the MPC controller subscription is now dead — update "
        "hero_mpc_controller.cpp (and this contract) together, deliberately."
    )
    # The MincoTrajectory publisher must actually be created, not just named.
    assert "create_publisher<interfaces::msg::MincoTrajectory>" in src, (
        "MincoTrajectory create_publisher call missing in minco_smoother.cpp"
    )


def test_controller_subscribes_configured_topic() -> None:
    """Subscriber side: MPC uses the configured topic parameter."""
    src = _read(CONTROLLER_SRC)
    assert "minco_trajectory_topic" in src
    assert "smoother_server/minco_polynomial_trajectory" in src
    # The MincoTrajectory subscription must actually be created, not just named.
    assert (
        "create_subscription<interfaces::msg::MincoTrajectory>" in src
    ), "MincoTrajectory create_subscription call missing in hero_mpc_controller.cpp"


def test_launch_names_smoother_node_smoother_server() -> None:
    """Launch side: the nav2_smoother node must be named 'smoother_server'.

    The default relative parameter resolves against the common namespace, and
    the smoother node name remains part of that default contract.
    """
    src = _read(NAVIGATION_LAUNCH)
    named = re.findall(r'name="([^"]+)"', src)
    assert named.count(SMOOTHER_NODE_NAME) >= 1, (
        f"navigation_launch.py no longer names any node "
        f"'{SMOOTHER_NODE_NAME}'. The MPC subscription hardcodes "
        f"'{RESOLVED_TOPIC}', which only resolves if the smoother node keeps "
        "this exact name."
    )
    # The smoother_server name must belong to the nav2_smoother package, not
    # accidentally to some other node.
    smoother_blocks = re.findall(
        r'package="nav2_smoother".{0,400}?name="([^"]+)"', src, re.DOTALL
    )
    assert smoother_blocks, (
        "no nav2_smoother node definition found in navigation_launch.py"
    )
    assert all(
        name == SMOOTHER_NODE_NAME for name in smoother_blocks
    ), f"nav2_smoother node renamed: {smoother_blocks}"


def test_topic_pair_resolves_to_same_absolute_topic() -> None:
    """End-to-end pin: '~/leaf' on node 'smoother_server' == hardcoded topic.

    Ties the three pins together: the private topic the smoother advertises,
    resolved under the launch-assigned node name, must equal the absolute
    topic the controller subscribes to.
    """
    smoother_src = _read(SMOOTHER_SRC)
    controller_src = _read(CONTROLLER_SRC)
    launch_src = _read(NAVIGATION_LAUNCH)

    assert f'"~/{TOPIC_LEAF}"' in smoother_src
    assert "minco_trajectory_topic" in controller_src
    assert f'name="{SMOOTHER_NODE_NAME}"' in launch_src

    assert f'"{SMOOTHER_NODE_NAME}/{TOPIC_LEAF}"' in controller_src
