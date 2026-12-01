"""The generated Python types exist and carry the agreed constants and fields."""
from kestrel_interfaces.action import ExecuteMission
from kestrel_interfaces.msg import Mission, MissionStep, RobotState
from kestrel_interfaces.srv import SetMode


def test_robot_state_modes_are_distinct():
    modes = [RobotState.MODE_IDLE, RobotState.MODE_MANUAL, RobotState.MODE_AUTONOMOUS,
             RobotState.MODE_DOCKING, RobotState.MODE_ESTOP, RobotState.MODE_FAULT]
    assert len(set(modes)) == len(modes)


def test_mission_holds_ordered_steps():
    m = Mission(id='M-1', name='demo', priority=Mission.PRIORITY_HIGH, steps=[
        MissionStep(type=MissionStep.GOTO, target='shelf_B3'),
        MissionStep(type=MissionStep.VERIFY_ITEM, target='shelf_B3', expected_class='box'),
        MissionStep(type=MissionStep.DOCK, target='dock_A'),
    ])
    assert [s.target for s in m.steps] == ['shelf_B3', 'shelf_B3', 'dock_A']
    assert m.steps[1].expected_class == 'box'


def test_action_and_service_parts():
    goal = ExecuteMission.Goal(mission=Mission(id='M-2'))
    feedback = ExecuteMission.Feedback(progress=0.5, eta_s=12.0)
    result = ExecuteMission.Result(success=True, steps_completed=3)
    assert goal.mission.id == 'M-2' and feedback.progress == 0.5 and result.success
    assert SetMode.Request(mode=RobotState.MODE_MANUAL).mode == RobotState.MODE_MANUAL
