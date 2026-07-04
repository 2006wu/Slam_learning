from turtlebot_keyboard.scripted_controller import default_square_plan
from turtlebot_keyboard.scripted_controller import total_duration_sec


def test_default_square_plan_has_expected_shape():
    plan = default_square_plan()

    assert len(plan) == 9
    assert plan[0].label == 'forward_1'
    assert plan[-1].label == 'settle'


def test_total_duration_matches_sum_of_steps():
    plan = default_square_plan()

    assert abs(total_duration_sec(plan) - 21.2) < 1e-9
