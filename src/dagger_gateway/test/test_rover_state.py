#!/usr/bin/env python3
"""The operating state machine, alerts and link-loss policy. NO ROS, NO SOCKETS.

    python3 src/dagger_gateway/test/test_rover_state.py     (or pytest)
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
from dagger_gateway import api_pb2 as pb  # noqa: E402
from dagger_gateway.rover_state import CHECKS, RoverCore, Settings  # noqa: E402


class Actions:
    def __init__(self):
        self.calls = []

    def follow_off(self, why):
        self.calls.append(("follow_off", why))

    def pause_route(self, why):
        self.calls.append(("pause_route", why))


def make(**kw):
    events, actions = [], Actions()
    core = RoverCore(Settings(**kw), events.append, actions)
    return core, events, actions


def all_checks(status, override=None):
    c = {cid: (status, {}) for cid, _ in CHECKS}
    c.update(override or {})
    return c


def changes(events):
    return [(e.state_changed.from_state, e.state_changed.to_state, e.state_changed.reason)
            for e in events if e.WhichOneof("kind") == "state_changed"]


def active(core):
    return [a.code for a in core.alerts.sorted()]


def test_starting_then_ready_then_not_ready():
    core, ev, _ = make()
    assert core.state == pb.OPERATING_STATE_STARTING
    core.set_checks(all_checks(pb.CHECK_STATUS_PASS, {pb.CHECK_POSITION: (pb.CHECK_STATUS_PENDING, {})}))
    assert core.state == pb.OPERATING_STATE_STARTING
    core.set_checks(all_checks(pb.CHECK_STATUS_PASS))
    assert core.state == pb.OPERATING_STATE_READY
    core.set_checks(all_checks(pb.CHECK_STATUS_PASS, {pb.CHECK_CAMERA: (pb.CHECK_STATUS_FAIL, {})}))
    assert core.state == pb.OPERATING_STATE_NOT_READY, "a failing check is never READY"
    core.set_checks(all_checks(pb.CHECK_STATUS_WARN))
    assert core.state == pb.OPERATING_STATE_READY, "WARN is usable"
    assert changes(ev)[-2:] == [
        (pb.OPERATING_STATE_READY, pb.OPERATING_STATE_NOT_READY, pb.STATE_REASON_READINESS),
        (pb.OPERATING_STATE_NOT_READY, pb.OPERATING_STATE_READY, pb.STATE_REASON_READINESS)]


def test_stop_latches_and_its_alert_ends_with_it():
    core, ev, _ = make()
    core.set_checks(all_checks(pb.CHECK_STATUS_PASS))
    core.stop()
    assert core.state == pb.OPERATING_STATE_STOPPED
    assert active(core) == [pb.ALERT_STOPPED_BY_OPERATOR]
    core.set_checks(all_checks(pb.CHECK_STATUS_PASS))
    core.set_following(True)
    assert core.state == pb.OPERATING_STATE_STOPPED, "nothing overrides the latch"
    core.set_following(False)
    core.release()
    assert core.state == pb.OPERATING_STATE_READY and active(core) == []
    kinds = [e.WhichOneof("kind") for e in ev]
    assert kinds.count("alert_raised") == 1 and kinds.count("alert_cleared") == 1
    raised = next(e.alert_raised for e in ev if e.WhichOneof("kind") == "alert_raised")
    assert next(e.alert_cleared for e in ev if e.WhichOneof("kind") == "alert_cleared") == raised.id


def test_follow_off_after_silence_only_for_handshaken_apps():
    core, ev, act = make()
    core.set_checks(all_checks(pb.CHECK_STATUS_PASS))
    core.set_following(True)
    assert core.state == pb.OPERATING_STATE_FOLLOWING
    core.link_tick([], now_s=100.0)                  # no handshaken app: nothing to enforce
    core.link_tick([1499], now_s=100.0)
    assert act.calls == []
    core.link_tick([200, 1500], now_s=100.2)         # any silent app counts
    assert act.calls == [("follow_off", "app silent 1.5 s")]
    assert core.state == pb.OPERATING_STATE_READY
    assert changes(ev)[-1] == (pb.OPERATING_STATE_FOLLOWING, pb.OPERATING_STATE_READY,
                               pb.STATE_REASON_APP_SILENT)
    core.set_following(True)                         # still enabled per /follow/state (dropped msg)
    core.link_tick([1700], now_s=100.4)
    assert len(act.calls) == 1, "resent at most once a second"
    core.link_tick([2600], now_s=101.3)
    assert len(act.calls) == 2


def test_disconnect_counts_as_silent_at_once():
    core, _, act = make()
    core.set_following(True)
    core.link_tick([float("inf")], now_s=5.0)
    assert act.calls == [("follow_off", "app silent 100.0 s")]


def test_route_pauses_and_stays_paused_when_the_app_returns():
    core, ev, act = make(route_pause_ms=3000)
    core.set_checks(all_checks(pb.CHECK_STATUS_PASS))
    core.route = "running"                           # Phase 3 sets this
    core.update(pb.STATE_REASON_OPERATOR)
    core.link_tick([2999], now_s=1.0)
    assert core.state == pb.OPERATING_STATE_RUNNING_ROUTE
    core.link_tick([3000], now_s=1.2)
    assert core.state == pb.OPERATING_STATE_PAUSED and ("pause_route", "app silent") in act.calls
    assert changes(ev)[-1][2] == pb.STATE_REASON_APP_SILENT
    a = core.alerts.active[pb.ALERT_PAUSED_APP_SILENT]
    assert a.severity == pb.SEVERITY_ACTION and a.values["seconds"] == 3.0
    core.link_tick([50], now_s=2.0)                  # the app is back
    assert core.state == pb.OPERATING_STATE_PAUSED, "stays paused until the operator resumes"
    core.stop()                                      # MK32 finding: no stale 'paused' card over STOPPED
    assert core.state == pb.OPERATING_STATE_STOPPED
    assert active(core) == [pb.ALERT_STOPPED_BY_OPERATOR]


def test_route_pause_bounds_are_enforced():
    assert Settings(route_pause_ms=500).route_pause_ms == 1500
    assert Settings(route_pause_ms=60000).route_pause_ms == 10000


def test_readiness_alerts_and_order():
    core, _, _ = make()
    core.set_checks(all_checks(pb.CHECK_STATUS_PASS, {
        pb.CHECK_HEADING: (pb.CHECK_STATUS_FAIL, {"valid_percent": 42.0}),
        pb.CHECK_REMOTE_CONTROL: (pb.CHECK_STATUS_FAIL, {}),
        pb.CHECK_BATTERY: (pb.CHECK_STATUS_WARN, {"percent": 25.0})}))
    assert active(core) == [pb.ALERT_RC_LINK_LOST, pb.ALERT_HEADING_UNKNOWN, pb.ALERT_BATTERY_LOW]
    core.set_checks(all_checks(pb.CHECK_STATUS_PASS, {
        pb.CHECK_BATTERY: (pb.CHECK_STATUS_FAIL, {"percent": 9.0})}))
    assert active(core) == [pb.ALERT_BATTERY_CRITICAL]
    core.set_checks(all_checks(pb.CHECK_STATUS_PASS, {pb.CHECK_BATTERY: (pb.CHECK_STATUS_WARN, {})}))
    assert active(core) == [], "no reading is not a low battery"
    msgs = core.readiness_msgs()
    assert [m.id for m in msgs] == [cid for cid, _ in CHECKS]
    cam = next(m for m in msgs if m.id == pb.CHECK_CAMERA)
    assert list(cam.blocks) == [pb.JOB_FOLLOW]
    src = next(m for m in msgs if m.id == pb.CHECK_DRIVE_SOURCE)
    assert list(src.blocks) == [pb.JOB_RUN_MAP_MISSION], "the drive source blocks map missions only"


# --- Step D2: indoor maps -----------------------------------------------------
def test_indoors_gps_blocks_gps_missions_only():
    core, _, _ = make()
    no_gps = {pb.CHECK_POSITION: (pb.CHECK_STATUS_FAIL, {}), pb.CHECK_HEADING: (pb.CHECK_STATUS_FAIL, {})}
    core.set_checks(all_checks(pb.CHECK_STATUS_PASS, no_gps))
    assert core.may_start(pb.JOB_RUN_ROUTE) == pb.REJECT_REASON_NOT_READY
    assert core.may_start(pb.JOB_RUN_MAP_MISSION) is None, "a map mission doesn't need GPS"
    core.set_checks(all_checks(pb.CHECK_STATUS_PASS, {
        **no_gps, pb.CHECK_DRIVE_SOURCE: (pb.CHECK_STATUS_FAIL, {"needs_switch": 1})}))
    assert core.may_start(pb.JOB_RUN_MAP_MISSION) == pb.REJECT_REASON_NOT_READY
    assert core.may_start(pb.JOB_FOLLOW) is None, "the drive source blocks map missions only"


def test_found_on_the_map_gps_no_longer_decides_ready():
    core, _, _ = make()
    no_gps = {pb.CHECK_POSITION: (pb.CHECK_STATUS_FAIL, {}), pb.CHECK_HEADING: (pb.CHECK_STATUS_FAIL, {})}
    core.set_checks(all_checks(pb.CHECK_STATUS_PASS, no_gps))
    assert core.state == pb.OPERATING_STATE_NOT_READY
    assert pb.ALERT_POSITION_NOT_ACCURATE in active(core)
    core.set_on_map(found=False, no_gps=True)
    assert core.state == pb.OPERATING_STATE_NOT_READY, "not found yet"
    assert pb.ALERT_POSITION_NOT_ACCURATE not in active(core), "indoors: no 'wait under open sky'"
    assert pb.ALERT_HEADING_UNKNOWN not in active(core)
    core.set_on_map(found=True, no_gps=True)
    assert core.state == pb.OPERATING_STATE_READY
    core.set_checks(all_checks(pb.CHECK_STATUS_PASS, {
        **no_gps, pb.CHECK_OBSTACLE_SENSOR: (pb.CHECK_STATUS_FAIL, {})}))
    assert core.state == pb.OPERATING_STATE_NOT_READY, "any other check still decides"
    core.set_checks(all_checks(pb.CHECK_STATUS_PASS, no_gps))
    core.set_on_map(found=False, no_gps=False)
    assert core.state == pb.OPERATING_STATE_NOT_READY and pb.ALERT_POSITION_NOT_ACCURATE in active(core)


# --- Phase 3: routes and recordings -------------------------------------------

def ready():
    core, ev, act = make()
    core.set_checks(all_checks(pb.CHECK_STATUS_PASS))
    return core, ev, act


def test_a_route_runs_pauses_carries_on_and_finishes():
    core, ev, _ = ready()
    assert core.may_start(pb.JOB_RUN_ROUTE) is None
    core.route_started("r-1", [(0, 0), (1, 1), (2, 2)], 30.0)
    assert core.state == pb.OPERATING_STATE_RUNNING_ROUTE
    assert core.may_start(pb.JOB_RECORD_ROUTE) == pb.REJECT_REASON_NOT_IN_THIS_STATE, "one job at a time"
    core.route_paused()
    assert core.state == pb.OPERATING_STATE_PAUSED
    assert active(core) == [], "an operator's pause is not 'the app was silent'"
    core.route_resumed()
    core.route_reached(0)
    core.route_reached(1)
    assert core.target == 2
    reached = [e.waypoint_reached.index for e in ev if e.WhichOneof("kind") == "waypoint_reached"]
    assert reached == [1, 2], "1-based, as the app shows them"
    core.route_finished()
    assert core.state == pb.OPERATING_STATE_READY
    assert changes(ev)[-1] == (pb.OPERATING_STATE_RUNNING_ROUTE, pb.OPERATING_STATE_READY,
                               pb.STATE_REASON_ROUTE_FINISHED)


def test_return_to_home_is_its_own_state_and_arrives_home():
    core, ev, _ = ready()
    assert core.may_start(pb.JOB_COME_HOME) is None
    core.route_started("", [(0, 0), (0, 1)], 10.0, home=True)
    assert core.state == pb.OPERATING_STATE_COMING_HOME
    core.route_paused()
    assert core.state == pb.OPERATING_STATE_PAUSED
    core.route_resumed()
    assert core.state == pb.OPERATING_STATE_COMING_HOME
    core.route_finished()
    assert core.state == pb.OPERATING_STATE_READY and not core.going_home
    assert changes(ev)[-1] == (pb.OPERATING_STATE_COMING_HOME, pb.OPERATING_STATE_READY,
                               pb.STATE_REASON_HOME_REACHED)


def test_nav2_giving_up_pauses_with_cant_find_a_way():
    core, ev, _ = ready()
    core.route_started("r-1", [(0, 0), (1, 1)], 10.0)
    core.route_failed()
    assert core.state == pb.OPERATING_STATE_PAUSED
    assert active(core) == [pb.ALERT_NO_PATH]
    assert changes(ev)[-1][2] == pb.STATE_REASON_PATH_BLOCKED
    core.route_cancelled()
    assert core.state == pb.OPERATING_STATE_READY and active(core) == [], "the alert ends with the pause"


def test_a_start_is_refused_by_a_failing_check_that_blocks_it_only():
    core, _, _ = make()
    core.set_checks(all_checks(pb.CHECK_STATUS_PASS, {pb.CHECK_CAMERA: (pb.CHECK_STATUS_FAIL, {})}))
    assert core.state == pb.OPERATING_STATE_NOT_READY
    assert core.may_start(pb.JOB_RUN_ROUTE) is None, "a broken camera must not stop routes"
    core.set_checks(all_checks(pb.CHECK_STATUS_PASS, {pb.CHECK_POSITION: (pb.CHECK_STATUS_FAIL, {})}))
    assert core.may_start(pb.JOB_RUN_ROUTE) == pb.REJECT_REASON_NOT_READY
    assert core.may_start(pb.JOB_RECORD_ROUTE) == pb.REJECT_REASON_NOT_READY, "a recording is lat/lon"


def test_a_new_job_releases_a_stop_but_a_stop_keeps_the_recording():
    core, _, _ = ready()
    core.stop()
    assert core.may_start(pb.JOB_RECORD_ROUTE) is None, "starting a job is what releases a STOP"
    core.recording_started(object())
    assert core.state == pb.OPERATING_STATE_RECORDING and not core.stopped
    core.stop()
    assert core.state == pb.OPERATING_STATE_STOPPED and core.recording is not None
    assert core.may_start(pb.JOB_RUN_ROUTE) == pb.REJECT_REASON_NOT_IN_THIS_STATE, "save or discard first"
    core.recording_ended()
    assert core.state == pb.OPERATING_STATE_STOPPED, "saving after a STOP leaves it stopped"


def test_making_a_map_is_kept_after_a_stop_and_blocks_other_jobs():
    core, _, act = ready()
    assert core.may_start(pb.JOB_MAKE_MAP) is None
    core.mapping_started()
    assert core.state == pb.OPERATING_STATE_MAPPING
    assert core.may_start(pb.JOB_RUN_ROUTE) == pb.REJECT_REASON_NOT_IN_THIS_STATE, "save or discard first"
    core.stop()
    assert core.state == pb.OPERATING_STATE_STOPPED and core.mapping
    core.link_tick([60_000], now_s=1.0)
    assert act.calls == [], "app silence changes nothing while the operator drives"
    core.set_mapping(False)                          # the map manager: saved or discarded
    assert not core.mapping and core.may_start(pb.JOB_RUN_ROUTE) is None


def test_making_a_map_needs_the_lidar_not_gps():
    core, _, _ = ready()
    core.set_checks(all_checks(pb.CHECK_STATUS_PASS, {pb.CHECK_POSITION: (pb.CHECK_STATUS_FAIL, {})}))
    assert core.may_start(pb.JOB_MAKE_MAP) is None, "indoors: no GPS needed"
    core.set_checks(all_checks(pb.CHECK_STATUS_PASS, {pb.CHECK_OBSTACLE_SENSOR: (pb.CHECK_STATUS_FAIL, {})}))
    assert core.may_start(pb.JOB_MAKE_MAP) == pb.REJECT_REASON_NOT_READY


def test_silence_while_recording_changes_nothing():
    core, _, act = ready()
    core.recording_started(object())
    core.link_tick([60_000], now_s=1.0)
    assert core.state == pb.OPERATING_STATE_RECORDING and act.calls == []


def test_a_rover_without_a_battery_monitor_has_no_battery_check():
    events, actions = [], Actions()
    core = RoverCore(Settings(), events.append, actions, omit_checks=(pb.CHECK_BATTERY,))
    core.set_checks(all_checks(pb.CHECK_STATUS_PASS, {pb.CHECK_BATTERY: (pb.CHECK_STATUS_WARN, {})}))
    assert pb.CHECK_BATTERY not in [m.id for m in core.readiness_msgs()]
    assert core.state == pb.OPERATING_STATE_READY and active(core) == []


def test_the_autopilot_disagreeing_with_gps_replaces_not_accurate():
    core, _, _ = make()
    core.set_checks(all_checks(pb.CHECK_STATUS_PASS, {pb.CHECK_POSITION: (pb.CHECK_STATUS_FAIL, {})}))
    assert pb.ALERT_POSITION_NOT_ACCURATE in core.alerts.active
    core.set_position_disagrees(True, {"degrees": 129, "metres": 5.7})
    assert pb.ALERT_POSITION_DISAGREES in core.alerts.active
    assert pb.ALERT_POSITION_NOT_ACCURATE not in core.alerts.active, "the specific reason, not the general one"
    core.set_checks(all_checks(pb.CHECK_STATUS_PASS, {pb.CHECK_POSITION: (pb.CHECK_STATUS_FAIL, {})}))
    assert pb.ALERT_POSITION_NOT_ACCURATE not in core.alerts.active, "still, on the next readiness round"
    core.set_position_disagrees(False, {})
    assert pb.ALERT_POSITION_NOT_ACCURATE in core.alerts.active and pb.ALERT_POSITION_DISAGREES not in core.alerts.active


def test_gps_lost_pauses_with_a_question_that_ends_with_the_pause():
    core, events, _ = make()
    core.set_checks(all_checks(pb.CHECK_STATUS_PASS))
    core.route_started("r-1", [(0, 0), (1, 1)], 10.0)
    core.route_paused(pb.STATE_REASON_GPS_LOST)
    a = core.alerts.active.get(pb.ALERT_GPS_LOST)
    assert core.state == pb.OPERATING_STATE_PAUSED and a is not None and a.severity == pb.SEVERITY_ACTION
    assert dict(a.values) == {}, "the first time: no metres yet"
    core.route_resumed()
    assert pb.ALERT_GPS_LOST not in core.alerts.active
    core.gps_ask_lidar_m = 50.4
    core.route_paused(pb.STATE_REASON_GPS_LOST)
    assert dict(core.alerts.active[pb.ALERT_GPS_LOST].values) == {"lidar_m": 50.0}, "asked again, with how far"
    core.route_cancelled()
    assert pb.ALERT_GPS_LOST not in core.alerts.active


def test_on_the_map_in_use_gps_does_not_hold_back_home_or_go_to_a_place():
    # Owner, 2026-11-17: driven by hand indoors, then home or to a place, on the map.
    core, _, _ = make()
    no_gps = {pb.CHECK_POSITION: (pb.CHECK_STATUS_FAIL, {}), pb.CHECK_HEADING: (pb.CHECK_STATUS_FAIL, {})}
    core.set_checks(all_checks(pb.CHECK_STATUS_PASS, no_gps))
    assert core.may_start(pb.JOB_COME_HOME) == pb.REJECT_REASON_NOT_READY, "not on a map: GPS needed"
    assert core.may_start(pb.JOB_GO_TO_PLACE) == pb.REJECT_REASON_NOT_READY
    core.set_on_map(found=True, no_gps=True)
    assert core.may_start(pb.JOB_COME_HOME) is None and core.may_start(pb.JOB_GO_TO_PLACE) is None
    assert core.may_start(pb.JOB_RUN_ROUTE) == pb.REJECT_REASON_NOT_READY, "a GPS mission still needs GPS"
    pos = next(c for c in core.readiness_msgs() if c.id == pb.CHECK_POSITION)
    assert pb.JOB_COME_HOME not in pos.blocks and pb.JOB_GO_TO_PLACE not in pos.blocks
    assert pb.JOB_RUN_ROUTE in pos.blocks, "the app shows what still holds what back"


def test_go_to_a_place_arrives_with_its_own_reason():
    core, ev, _ = ready()
    core.route_started("", [(0, 0)], 5.0, place=True)
    assert core.state == pb.OPERATING_STATE_RUNNING_ROUTE and core.going_to
    core.route_finished()
    assert changes(ev)[-1] == (pb.OPERATING_STATE_RUNNING_ROUTE, pb.OPERATING_STATE_READY,
                               pb.STATE_REASON_PLACE_REACHED)
    assert not core.going_to
    core.route_started("", [(0, 0)], 5.0, place=True)
    core.stop()
    assert not core.going_to, "STOP ends it"


def test_who_drives_in_words_an_operator_understands():
    """Owner, 2026-12-23: MANUAL on the sticks, AUTO driving itself, HOLD held still; else nothing."""
    from dagger_gateway.rover_state import drive_mode
    assert drive_mode("MANUAL") == pb.DRIVE_MODE_MANUAL and drive_mode("ACRO") == pb.DRIVE_MODE_MANUAL
    assert drive_mode("GUIDED") == pb.DRIVE_MODE_AUTO and drive_mode("AUTO") == pb.DRIVE_MODE_AUTO
    assert drive_mode("RTL") == pb.DRIVE_MODE_AUTO and drive_mode("SMART_RTL") == pb.DRIVE_MODE_AUTO
    assert drive_mode("HOLD") == pb.DRIVE_MODE_HOLD and drive_mode("LOITER") == pb.DRIVE_MODE_HOLD
    assert drive_mode("INITIALISING") == pb.DRIVE_MODE_UNSPECIFIED, "starting up: nothing shown"
    assert drive_mode(None) == pb.DRIVE_MODE_UNSPECIFIED, "autopilot not heard: nothing shown"

if __name__ == "__main__":
    tests = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for t in tests:
        t()
        print(f"ok    {t.__name__}")
    print(f"\n{len(tests)} passed")
