from concurrent.futures import Future
import math
import sys
import threading
from types import SimpleNamespace as NS
from unittest.mock import Mock
import pytest

sys.modules.setdefault("rclpy.action", NS(ActionClient=Mock))
from mqtt_bridge.plugins.navigation_bridge import NavigationBridge

SUCCEEDED, CANCELED = 4, 5


def bridge():
    nav = NavigationBridge.__new__(NavigationBridge)
    nav.node = NS(get_logger=lambda: Mock(), _command_registry=None)
    nav._nav_frame_id = "map"
    nav._nav_active_action_ids, nav._nav_goal_handles, nav._nav_last_goals = {}, {}, {}
    nav._nav_pending_cancels, nav._nav_feedback, nav._nav_closing = {}, {}, {}
    nav._nav_lock = threading.RLock()
    nav._nav_types = {"GoalStatus": NS(STATUS_SUCCEEDED=SUCCEEDED, STATUS_ABORTED=6, STATUS_CANCELED=CANCELED)}
    nav._publish_nav_status, nav._send_nav_goal, nav._build_nav_goal = Mock(), Mock(), Mock(return_value=object())
    return nav


def command(**extra):
    return {"source_type":"edge", "command":"goto", "action_id":"backend-action", "reference_frame":"map",
            "nav_frame_coords":True, "position":{"x":1.,"y":2.,"z":0.}, **extra}


@pytest.mark.parametrize("source,allowed", [("edge",True),("tele",True),(None,False),("sim_tele",False),("edit",False)])
def test_navigation_live_policy_is_sdk_policy(source, allowed):
    nav = bridge()
    nav._handle_navigation_command("twin", command(source_type=source))
    assert bool(nav._send_nav_goal.call_count) is allowed


def test_action_id_is_never_synthesized_and_invalid_frame_is_not_relabelled():
    nav = bridge()
    nav._handle_navigation_command("twin", command(action_id=None))
    nav._handle_navigation_command("twin", command(reference_frame="environment"))
    nav._send_nav_goal.assert_not_called()
    assert nav._publish_nav_status.call_args.args[2] == "failed"


def test_wxyz_and_explicit_degree_yaw_are_preserved():
    nav = bridge()
    assert nav._normalize_orientation(rotation=[math.sqrt(.5),0,0,math.sqrt(.5)]) == pytest.approx((math.sqrt(.5),0,0,math.sqrt(.5)))
    nav._handle_navigation_command("twin", command(yaw=90., coordinate_frame={"kind":"cartesian","yaw_units":"deg"}))
    assert nav._build_nav_goal.call_args.kwargs["yaw"] == pytest.approx(math.pi/2)


@pytest.mark.parametrize("position", [{"x":float("nan"),"y":0,"z":0},[0,float("inf"),0],{"x":True,"y":0,"z":0}])
def test_invalid_position_is_rejected(position):
    assert bridge()._normalize_position(position) is None


def test_cancel_ack_waits_for_nav2_and_stale_result_cannot_complete_new_action():
    nav = bridge()
    future = Future()
    nav._nav_active_action_ids["twin"]="old"
    nav._nav_goal_handles["twin"]=NS(cancel_goal_async=lambda:future)
    nav._cancel_nav_goal("twin", "cancel", "Stopped")
    nav._publish_nav_status.assert_not_called()
    future.set_result(NS(goals_canceling=[object()]))
    assert nav._publish_nav_status.call_args_list[0].args[1:3] == ("cancel","completed")
    nav._nav_active_action_ids["twin"]="new"
    nav._publish_nav_status.reset_mock()
    nav._on_nav_result("twin", "old", NS(result=lambda:NS(status=4)))
    nav._publish_nav_status.assert_not_called()


def test_late_goal_accept_is_cancelled_after_replacement():
    nav = bridge()
    nav._nav_active_action_ids["twin"]="new"
    goal = NS(accepted=True, cancel_goal_async=Mock())
    nav._on_nav_goal_response("twin","old","goto",NS(result=lambda:goal))
    goal.cancel_goal_async.assert_called_once()
    nav._publish_nav_status.assert_not_called()


def replacing_bridge():
    nav = bridge()
    client = NS(server_is_ready=lambda: True, send_goal_async=Mock(return_value=NS(add_done_callback=Mock())))
    nav._ensure_nav2_clients, nav._nav_clients = (lambda: True), {"goto": client}
    return nav


def test_replaced_goal_is_reported_cancelled_not_left_running():
    nav = replacing_bridge()
    old_handle = NS(cancel_goal_async=Mock())
    nav._nav_active_action_ids["twin"], nav._nav_goal_handles["twin"] = "old", old_handle
    NavigationBridge._send_nav_goal(nav, "twin", "new", "goto", object())
    old_handle.cancel_goal_async.assert_called_once()
    nav._publish_nav_status.assert_called_once_with("twin", "old", "cancelled", "Superseded by a new navigation goal")
    assert nav._nav_active_action_ids["twin"] == "new"


def test_goal_replaced_before_nav2_accepts_it_closes_both_it_and_its_pending_cancel():
    nav = replacing_bridge()
    nav._nav_active_action_ids["twin"] = "old"
    nav._nav_pending_cancels["twin"] = ("cancel", "Stopped", False)
    NavigationBridge._send_nav_goal(nav, "twin", "new", "goto", object())
    assert [c.args[1:3] for c in nav._publish_nav_status.call_args_list] == [("old", "cancelled"), ("cancel", "completed")]
    assert "twin" not in nav._nav_pending_cancels


def test_first_goal_reports_nothing_until_nav2_answers():
    nav = replacing_bridge()
    NavigationBridge._send_nav_goal(nav, "twin", "first", "goto", object())
    nav._publish_nav_status.assert_not_called()


def test_stopped_goal_replaced_before_nav2_accepts_it_gets_one_final_status():
    nav = replacing_bridge()
    nav._nav_active_action_ids["twin"] = "old"
    nav._nav_pending_cancels["twin"] = ("old", "Driver stopped", False)  # stop_all's shape
    NavigationBridge._send_nav_goal(nav, "twin", "new", "goto", object())
    assert [c.args[1:3] for c in nav._publish_nav_status.call_args_list] == [("old", "cancelled")]


def test_a_redelivered_goal_leaves_the_running_one_alone():
    nav = replacing_bridge()
    handle = NS(cancel_goal_async=Mock())
    nav._nav_active_action_ids["twin"], nav._nav_goal_handles["twin"] = "a", handle
    NavigationBridge._send_nav_goal(nav, "twin", "a", "goto", object())
    handle.cancel_goal_async.assert_not_called()
    nav._nav_clients["goto"].send_goal_async.assert_not_called()
    nav._publish_nav_status.assert_not_called()
    assert nav._nav_goal_handles["twin"] is handle


def running_goal(nav, action_id="goal"):
    cancel, result = Future(), Future()
    nav._nav_active_action_ids["twin"] = action_id
    nav._nav_goal_handles["twin"] = NS(cancel_goal_async=lambda: cancel)
    return cancel, result


def finals(nav):
    return [c.args[1:3] for c in nav._publish_nav_status.call_args_list]


@pytest.mark.parametrize("result_first", [False, True])
def test_platform_cancel_reports_the_goal_cancelled_once(result_first):
    nav = bridge()
    cancel, _ = running_goal(nav)
    nav._handle_navigation_command("twin", {"source_type": "edge", "command": "stop"})  # backend cancel: no action_id
    confirm = lambda: cancel.set_result(NS(goals_canceling=[object()]))
    arrive = lambda: nav._on_nav_result("twin", "goal", NS(result=lambda: NS(status=CANCELED)))
    for step in ((arrive, confirm) if result_first else (confirm, arrive)):
        step()
    assert finals(nav) == [("goal", "cancelled")]


def test_explicit_stop_is_acked_and_its_goal_cancelled_once():
    nav = bridge()
    cancel, _ = running_goal(nav)
    nav._cancel_nav_goal("twin", "stop", "Navigation stopped")
    cancel.set_result(NS(goals_canceling=[object()]))
    nav._on_nav_result("twin", "goal", NS(result=lambda: NS(status=CANCELED)))
    assert finals(nav) == [("stop", "completed"), ("goal", "cancelled")]


@pytest.mark.parametrize("stop_id", ["goal", "stop"])
def test_goal_that_finishes_as_the_stop_arrives_keeps_its_own_result(stop_id):
    nav = bridge()
    cancel, _ = running_goal(nav)
    nav._cancel_nav_goal("twin", stop_id, "Navigation stopped")
    cancel.set_result(NS(goals_canceling=[]))  # Nav2: nothing left to cancel
    nav._on_nav_result("twin", "goal", NS(result=lambda: NS(status=SUCCEEDED)))
    expected = [("goal", "completed")] if stop_id == "goal" else [("stop", "failed"), ("goal", "completed")]
    assert finals(nav) == expected
    assert nav._nav_closing == {}


def test_goal_stopped_before_nav2_accepts_it_still_gets_a_final_status():
    nav = bridge()
    nav._nav_active_action_ids["twin"] = "goal"
    nav.stop_all()
    cancel, result = Future(), Future()
    handle = NS(accepted=True, cancel_goal_async=lambda: cancel, get_result_async=lambda: result)
    nav._on_nav_goal_response("twin", "goal", "goto", NS(result=lambda: handle))
    cancel.set_result(NS(goals_canceling=[]))  # Nav2 finished it first
    result.set_result(NS(status=SUCCEEDED))
    assert finals(nav) == [("goal", "completed")]


def test_rejected_goal_still_acks_its_queued_stop():
    nav = bridge()
    nav._nav_active_action_ids["twin"] = "goal"
    nav._cancel_nav_goal("twin", "stop", "Navigation stopped")
    nav._on_nav_goal_response("twin", "goal", "goto", NS(result=lambda: NS(accepted=False)))
    assert finals(nav) == [("goal", "failed"), ("stop", "completed")]
