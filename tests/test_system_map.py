from pathlib import Path

import pytest

from ros2_trace import system_map


def test_behavior_tree_parser_collects_literal_and_unresolved_topic_ports(tmp_path: Path) -> None:
    xml = """<root BTCPP_format="4"><BehaviorTree ID="Navigate">
      <Sequence name="main">
        <ControllerSelector topic_name="controller_selector" default_controller="FollowPath" />
        <FollowPath action_name="follow_path" goal="{goal}" />
        <Custom topic="{dynamic_topic}" />
      </Sequence>
    </BehaviorTree></root>"""
    result = system_map._parse_bt(tmp_path / "tree.xml", "tree.xml", xml)
    assert result is not None
    assert [item["value"] for item in result["topics"]] == ["controller_selector"]
    assert result["unresolved_topics"][0]["value"] == "{dynamic_topic}"
    nodes = result["trees"][0]["nodes"]
    assert {node["tag"] for node in nodes} == {
        "Sequence",
        "ControllerSelector",
        "FollowPath",
        "Custom",
    }
    assert not any(item["field"] == "action_name" for item in result["topics"])


def test_rviz_parser_collects_all_topic_values_and_display_metadata() -> None:
    pytest.importorskip("yaml")
    config = """Visualization Manager:
  Global Options:
    Fixed Frame: map
  Displays:
    - Class: rviz_default_plugins/LaserScan
      Name: Scan
      Enabled: true
      Topic:
        Reliability Policy: Best Effort
        Value: /scan
    - Class: rviz_default_plugins/Map
      Name: Map
      Enabled: false
      Topic:
        Value: /map
      Update Topic:
        Value: /map_updates
"""
    result, warning = system_map._parse_rviz("config/nav.rviz", config)
    assert warning is None
    assert result is not None
    assert result["fixed_frame"] == "map"
    assert [item["value"] for item in result["topics"]] == ["/scan", "/map", "/map_updates"]
    assert result["topics"][1]["enabled"] is False


def test_system_map_unions_workspace_and_run_evidence(tmp_path: Path) -> None:
    pytest.importorskip("yaml")
    workspace = tmp_path / "workspace"
    bt_dir = workspace / "behavior_trees"
    rviz_dir = workspace / "rviz"
    bt_dir.mkdir(parents=True)
    rviz_dir.mkdir()
    (bt_dir / "drive.xml").write_text(
        '<root><BehaviorTree ID="Drive"><FollowPath topic_name="/cmd_vel" /></BehaviorTree></root>',
        encoding="utf-8",
    )
    (rviz_dir / "robot.rviz").write_text(
        """Visualization Manager:
  Displays:
    - Class: rviz_default_plugins/LaserScan
      Name: Scan
      Topic:
        Value: /scan
""",
        encoding="utf-8",
    )
    detail = {
        "manifest": {"run_id": "run-a", "recording": {"topics": ["/expected"]}},
        "topics": [
            {"name": "/scan", "message_count": 5},
            {"name": "/bag_only", "message_count": 2},
        ],
    }
    result = system_map.build_system_map(workspace, detail)
    topics = {item["name"]: item for item in result["topics"]}
    assert set(topics) == {"/cmd_vel", "/scan", "/expected", "/bag_only"}
    assert topics["/expected"]["expected"] is True
    assert topics["/scan"]["message_count"] == 5
    assert topics["/cmd_vel"]["behavior_tree"][0]["node"] == "FollowPath"
    assert topics["/scan"]["rviz"][0]["display"] == "Scan"
    assert result["selected_run"] == "run-a"


def test_runtime_node_info_parser_separates_topics_services_and_actions() -> None:
    output = """/robot/controller
  Subscribers:
    /cmd_vel: geometry_msgs/msg/Twist
  Publishers:
    /odom: nav_msgs/msg/Odometry
  Service Servers:
    /reset: std_srvs/srv/Empty
  Action Clients:
    /navigate_to_pose: nav2_msgs/action/NavigateToPose
"""
    result = system_map._parse_node_info("/robot/controller", output)
    assert result["subscribers"] == [{"name": "/cmd_vel", "type": "geometry_msgs/msg/Twist"}]
    assert result["publishers"] == [{"name": "/odom", "type": "nav_msgs/msg/Odometry"}]
    assert result["service_servers"][0]["name"] == "/reset"
    assert result["action_clients"][0]["name"] == "/navigate_to_pose"
