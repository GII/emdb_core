"""
Requirement tests of the minimal node implementations (specification section 4.3): NODE-3.

The dummy nodes of this package and the minimal base classes of ``cognitive_nodes`` are ROS nodes:
they are built for real with the ``ros_context`` fixture and their methods are called directly,
without spinning them. Publishers are replaced by mocks.
"""

import asyncio
from unittest.mock import MagicMock

import numpy as np
import pytest

from builtin_interfaces.msg import Time as TimeMsg
from cognitive_node_interfaces.msg import Activation, Evaluation
from cognitive_node_interfaces.srv import Execute, SendSpace
from core.container import Container
from core_interfaces.msg import Container as ContainerMsg
from std_msgs.msg import String

from cognitive_nodes.cnode import CNode
from cognitive_nodes.episode import Episode
from cognitive_nodes.policy import PolicyAsync
from cognitive_nodes.robot_purpose import RobotPurpose
from cognitive_nodes.world_model import WorldModel
from dummy_nodes.dummy_drive import DriveDummy
from dummy_nodes.dummy_goal import GoalDummy
from dummy_nodes.dummy_pnodes import (
    ActivatedDummyPNode,
    DummyPNode,
    NonActivatedDummyPNode,
    RandomDummyPNode,
)

DUMMY_SPACE = "cognitive_nodes.space.ActivatedDummySpace"  # as configured in the experiment YAML files


def perception(x=0.0):
    container = Container("sensor", 1, "perception", labels=["x"])
    container.push(np.array([[x]]), timestamps=np.array([1.0]))
    return container


def set_inputs(node, values, sec=1):
    """Fill the activation inputs of a node as its subscriptions would, and mark them as updated."""
    for name, value in values.items():
        msg = Activation()
        msg.activation = float(value)
        msg.timestamp = TimeMsg(sec=sec)
        msg.node_name = name
        msg.node_type = node.activation_inputs[name]["node_type"]
        node.activation_inputs[name]["data"] = msg
        node.activation_inputs[name]["updated"] = True


def evaluation(value, sec, drive_name="drive_dummy"):
    msg = Evaluation()
    msg.drive_name = drive_name
    msg.evaluation = float(value)
    msg.timestamp = TimeMsg(sec=sec)
    return msg


@pytest.fixture
def make_node(ros_context):
    nodes = []

    def factory(cls, name, **params):
        node = cls(name=name, **params)
        nodes.append(node)
        return node

    yield factory
    for node in nodes:
        node.destroy_node()


# NODE-3: minimal implementations of the node types are available, so that the mechanism under study
# can be isolated from the rest of the architecture


@pytest.mark.req("NODE-3")
@pytest.mark.parametrize(
    "cls, expected", [(ActivatedDummyPNode, 1.0), (NonActivatedDummyPNode, 0.0)]
)
def test_dummy_pnodes_have_a_fixed_activation(make_node, cls, expected):
    pnode = make_node(cls, "dummy_pnode", space_class=DUMMY_SPACE)

    for x in (0.0, 5.0, -3.0):
        result = pnode.calculate_activation(perception=perception(x), activation_list={})
        assert result.activation == expected
    assert pnode.node_type == "PNode"


@pytest.mark.req("NODE-3")
def test_dummy_pnodes_do_not_learn_and_send_an_empty_space(make_node):
    pnode = make_node(ActivatedDummyPNode, "dummy_pnode", space_class=DUMMY_SPACE)
    pnode.add_points(perception(1.0), np.array([-1.0]))

    assert pnode.calculate_activation(perception=perception(1.0)).activation == 1.0
    response = pnode.send_pnode_space_callback(SendSpace.Request(), SendSpace.Response())
    assert response.space == ContainerMsg()


@pytest.mark.req("NODE-3")
def test_random_dummy_pnode_is_reproducible_with_a_seed(make_node):
    first = make_node(RandomDummyPNode, "random_a", space_class=DUMMY_SPACE, random_seed=42)
    second = make_node(RandomDummyPNode, "random_b", space_class=DUMMY_SPACE, random_seed=42)

    values_a = [first.calculate_activation().activation for _ in range(5)]
    values_b = [second.calculate_activation().activation for _ in range(5)]

    assert values_a == values_b
    assert all(0.0 <= value < 1.0 for value in values_a)
    assert len(set(values_a)) > 1


@pytest.mark.req("NODE-3")
def test_dummy_pnode_base_class_has_no_activation(make_node):
    pnode = make_node(DummyPNode, "dummy_base", space_class=DUMMY_SPACE)
    with pytest.raises(NotImplementedError):
        pnode.calculate_activation()


@pytest.mark.req("NODE-3")
def test_dummy_drive_is_never_satisfied(make_node):
    drive = make_node(
        DriveDummy, "drive_dummy", neighbors=[{"name": "need_dummy", "node_type": "RobotPurpose"}]
    )
    assert drive.evaluate().evaluation == 1.0

    set_inputs(drive, {"need_dummy": 0.7})
    result = drive.calculate_activation(activation_list=drive.activation_inputs)
    assert result.activation == pytest.approx(0.7)


@pytest.mark.req("NODE-3")
def test_dummy_goal_never_rewards(make_node):
    goal = make_node(GoalDummy, "goal_dummy", neighbors=[{"name": "drive_dummy", "node_type": "Drive"}])
    goal.read_evaluation_callback(evaluation(0.9, sec=1))
    goal.read_evaluation_callback(evaluation(0.1, sec=2))

    assert goal.get_reward()[0] == 0.0


@pytest.mark.req("NODE-3")
def test_dummy_goal_is_activated_by_its_drive(make_node):
    goal = make_node(GoalDummy, "goal_dummy", neighbors=[{"name": "drive_dummy", "node_type": "Drive"}])
    set_inputs(goal, {"drive_dummy": 0.6})

    goal.calculate_activation(None, goal.activation_inputs)

    assert goal.activation.activation == pytest.approx(0.6)


@pytest.mark.req("NODE-3")
def test_base_world_model_is_always_active_and_predicts_no_change(make_node):
    world_model = make_node(WorldModel, "wm_minimal")

    assert world_model.calculate_activation().activation == 1.0
    assert world_model.metacognitive_params["confidence"] == 1.0
    predicted = world_model.predict(Episode(old_perception=perception(3.0)))
    assert predicted.perception.read_numpy()[0].tolist() == [[3.0]]


@pytest.mark.req("NODE-3")
def test_base_robot_purpose_has_a_constant_activation(make_node):
    purpose = make_node(RobotPurpose, "need_minimal", weight=0.4, drive_id="drive_dummy")
    assert [purpose.calculate_activation().activation for _ in range(3)] == [pytest.approx(0.4)] * 3


@pytest.mark.req("NODE-3")
def test_base_cnode_is_the_product_of_minimal_nodes(make_node):
    cnode = make_node(
        CNode,
        "cnode_minimal",
        neighbors=[
            {"name": "goal_dummy", "node_type": "Goal"},
            {"name": "wm_minimal", "node_type": "WorldModel"},
            {"name": "dummy_pnode", "node_type": "PNode"},
        ],
    )
    set_inputs(cnode, {"goal_dummy": 0.5, "wm_minimal": 1.0, "dummy_pnode": 1.0})

    result = asyncio.run(cnode.calculate_activation(activation_list=cnode.activation_inputs))

    assert result.activation == pytest.approx(0.5)


@pytest.mark.req("NODE-3")
def test_async_policy_publishes_its_name_when_executed(make_node):
    policy = make_node(
        PolicyAsync,
        "policy_minimal",
        publisher_msg="std_msgs.msg.String",
        publisher_topic="policy_minimal/run",
    )
    policy.publisher = MagicMock()

    response = policy.execute_callback(Execute.Request(), Execute.Response())

    assert response.policy == "policy_minimal"
    published = policy.publisher.publish.call_args.args[0]
    assert isinstance(published, String)
    assert published.data == "policy_minimal"
