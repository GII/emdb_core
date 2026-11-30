"""
Requirement tests of the cognitive node base class (specification sections 4.1 and 4.3): NODE-1, NODE-4
and SW-4.

The nodes are real ROS nodes spinning in the background executor of the ``ros_graph`` fixture, and the
test talks to them only through their ROS topics and services, from the client node of that fixture.
``ProductNode`` is a minimal concrete subclass of ``CognitiveNode``: it only adds what the base class
leaves to its subclasses (how the activation is combined and how the confidence is computed). Real
knowledge elements of ``cognitive_nodes`` are used where the test is about them.

The neighbours of a node under test are played by publishers of the client node: they publish in the
activation topic of the neighbour, as a real neighbour would.
"""

import inspect
import itertools
import os
import time

import pytest
from rclpy.time import Time

from cognitive_node_interfaces.msg import Activation
from cognitive_node_interfaces.srv import (
    AddNeighbor,
    DeleteNeighbor,
    GetActivation,
    GetConfidence,
    GetInformation,
    SetActivationTopic,
)
from core.cognitive_node import CognitiveNode

TIMEOUT = 15.0
_names = itertools.count()


def unique(prefix):
    """A node name not used before in this process (the ROS graph keeps destroyed names for a while)."""
    return f"{prefix}_{os.getpid()}_{next(_names)}"


class ProductNode(CognitiveNode):
    """
    Minimal concrete cognitive node: its activation is the product of those of its neighbours, or a fixed
    value when it has none, and its confidence is a fixed value.
    """

    def __init__(self, name, node_type="CNode", value=0.0, confidence=0.0, **params):
        super().__init__(name, "test_req_cognitive_node.ProductNode", node_type=node_type, **params)
        self.value = value
        self.confidence = confidence

    def calculate_activation(self, perception=None, activation_list=None):
        if activation_list is None:  # get_activation service: the answer is a list (float32[])
            return [float(self.activation.activation)]
        if activation_list:
            self.calculate_activation_prod(activation_list)
        else:
            self.activation.activation = float(self.value)
            self.activation.timestamp = self.get_clock().now().to_msg()
        return self.activation

    def calculate_metacognitive_parameters(self):
        self.metacognitive_params["confidence"] = float(self.confidence)


class MinConfidenceNode(ProductNode):
    """Its confidence is the lowest confidence published by its neighbours, read with the base helpers."""

    def process_metacognitive_parameters(self, activation_list):
        confidences = [
            self.read_metacognitive_parameters(entry["data"]).get("confidence", 0.0)
            for entry in activation_list.values()
        ]
        if confidences:
            self.metacognitive_params["confidence"] = float(min(confidences))


def activation_msg(name, value, node_type="PNode", stamp=None, confidence=None):
    msg = Activation()
    msg.node_name = name
    msg.node_type = node_type
    msg.activation = float(value)
    msg.timestamp = stamp
    if confidence is not None:
        msg.metacognitive_params.parameter_names = ["confidence"]
        msg.metacognitive_params.parameter_values = [float(confidence)]
    return msg


class FakeNeighbor:
    """A neighbour that is not under test: a publisher of the client node in its activation topic."""

    def __init__(self, graph, name, node_type="PNode"):
        self.graph = graph
        self.name = name
        self.node_type = node_type
        self.pub = graph.publisher(Activation, f"cognitive_node/{name}/activation")

    def publish(self, value, confidence=None, stamp=None):
        stamp = stamp or self.graph.client_node.get_clock().now().to_msg()
        self.pub.publish(activation_msg(self.name, value, self.node_type, stamp, confidence))


@pytest.fixture
def make_node(ros_graph):
    """Build a node, add it to the executor and wait until the client sees its services."""

    def factory(cls=ProductNode, name=None, neighbors=(), **params):
        node = cls(name or unique("node"), **params)
        node.apply_neighbors(list(neighbors))  # as the execution node does before the node spins
        ros_graph.add(node)
        ros_graph.call(GetInformation, f"cognitive_node/{node.name}/get_information", timeout=TIMEOUT)
        return node

    return factory


def activations_of(graph, name):
    return graph.subscribe(Activation, f"cognitive_node/{name}/activation")


def feed_until(graph, neighbors_values, condition, message, confidences=None):
    """Publish the neighbours' activations again and again until ``condition()`` holds."""

    def step():
        for neighbor, value in neighbors_values:
            confidence = confidences.get(neighbor.name) if confidences else None
            neighbor.publish(value, confidence)
        return condition()

    graph.wait_for(step, timeout=TIMEOUT, period=0.05, message=message)


def neighbor(name, node_type):
    return {"name": name, "node_type": node_type}


# NODE-1: all knowledge elements extend a common base class


KNOWLEDGE_ELEMENT_CLASSES = [
    ("cognitive_nodes.robot_purpose", "RobotPurpose", "RobotPurpose"),  # needs and missions
    ("cognitive_nodes.drive", "Drive", "Drive"),
    ("cognitive_nodes.goal", "Goal", "Goal"),
    ("cognitive_nodes.perception", "Perception", "Perception"),
    ("cognitive_nodes.pnode", "PNode", "PNode"),
    ("cognitive_nodes.cnode", "CNode", "CNode"),
    ("cognitive_nodes.world_model", "WorldModel", "WorldModel"),
    ("cognitive_nodes.utility_model", "UtilityModel", "UtilityModel"),
    ("cognitive_nodes.policy", "Policy", "Policy"),
]


@pytest.mark.req("NODE-1")
@pytest.mark.parametrize("module_name, class_name, node_type", KNOWLEDGE_ELEMENT_CLASSES)
def test_every_knowledge_element_class_extends_the_cognitive_node_base_class(
    module_name, class_name, node_type
):
    module = pytest.importorskip(module_name)
    cls = getattr(module, class_name)
    assert issubclass(cls, CognitiveNode)
    assert inspect.signature(cls.__init__).parameters["node_type"].default == node_type


@pytest.mark.req("NODE-1")
def test_every_node_class_of_the_cognitive_nodes_package_extends_the_base_class():
    # Every class of the package that computes an activation is a cognitive node. Some modules cannot be
    # imported here: llm_exploration and dreaming (tareas_pendientes.md §1 #1 and #2) and alignment, which
    # needs the ollama package, not installed in the test environment.
    import importlib
    import pkgutil

    import cognitive_nodes

    checked, not_imported = [], set()
    for info in pkgutil.iter_modules(cognitive_nodes.__path__):
        try:
            module = importlib.import_module(f"cognitive_nodes.{info.name}")
        except ImportError:
            not_imported.add(info.name)
            continue
        for _, cls in inspect.getmembers(module, inspect.isclass):
            if cls.__module__ == module.__name__ and hasattr(cls, "calculate_activation"):
                checked.append(cls)
                assert issubclass(cls, CognitiveNode), cls
    assert not_imported <= {"llm_exploration", "dreaming", "alignment"}
    assert len(checked) >= 30


# NODE-1: the base class computes and publishes the node's activation


@pytest.mark.req("NODE-1", "NODE-4")
def test_node_without_inputs_publishes_its_activation_periodically(ros_graph, make_node):
    node = make_node(value=0.7)
    received = activations_of(ros_graph, node.name)

    ros_graph.wait_for(lambda: len(received) >= 5, timeout=TIMEOUT, message="periodic activations")
    assert all(msg.node_name == node.name for msg in received)
    assert all(msg.activation == pytest.approx(0.7) for msg in received)
    stamps = [Time.from_msg(msg.timestamp).nanoseconds for msg in received]
    assert stamps == sorted(stamps) and stamps[-1] > stamps[0]


@pytest.mark.req("NODE-1")
def test_activation_is_computed_from_the_activations_of_the_neighbors(ros_graph, make_node):
    a = FakeNeighbor(ros_graph, unique("a"))
    b = FakeNeighbor(ros_graph, unique("b"), "WorldModel")
    node = make_node(neighbors=[neighbor(a.name, a.node_type), neighbor(b.name, b.node_type)])
    received = activations_of(ros_graph, node.name)

    feed_until(
        ros_graph,
        [(a, 0.5), (b, 0.8)],
        lambda: any(msg.activation == pytest.approx(0.4) for msg in received),
        "activation 0.5 * 0.8",
    )
    received.clear()
    feed_until(
        ros_graph,
        [(a, 1.0), (b, 0.3)],
        lambda: any(msg.activation == pytest.approx(0.3) for msg in received),
        "activation 1.0 * 0.3",
    )


@pytest.mark.req("NODE-1")
def test_node_waits_until_every_input_is_updated_before_publishing(ros_graph, make_node):
    a = FakeNeighbor(ros_graph, unique("a"))
    b = FakeNeighbor(ros_graph, unique("b"))
    node = make_node(neighbors=[neighbor(a.name, a.node_type), neighbor(b.name, b.node_type)])
    received = activations_of(ros_graph, node.name)

    feed_until(ros_graph, [(a, 0.5)], lambda: node.activation_inputs[a.name]["updated"], "input a")
    time.sleep(0.5)
    assert received == []

    feed_until(ros_graph, [(a, 0.5), (b, 0.5)], lambda: len(received) > 0, "first activation")


@pytest.mark.req("NODE-1")
def test_activation_timestamp_is_the_oldest_of_the_inputs(ros_graph, make_node):
    a = FakeNeighbor(ros_graph, unique("a"))
    b = FakeNeighbor(ros_graph, unique("b"))
    node = make_node(neighbors=[neighbor(a.name, a.node_type), neighbor(b.name, b.node_type)])
    received = activations_of(ros_graph, node.name)
    old = Time(seconds=10).to_msg()
    times = itertools.count(20)

    def step():
        a.publish(0.5, stamp=Time(seconds=next(times)).to_msg())
        if not node.activation_inputs[b.name]["updated"] and not received:
            b.publish(0.5, stamp=old)
        return bool(received)

    ros_graph.wait_for(step, timeout=TIMEOUT, period=0.05, message="activation")
    assert Time.from_msg(received[0].timestamp).nanoseconds == Time(seconds=10).nanoseconds


@pytest.mark.req("NODE-1")
def test_override_activation_raises_the_computed_activation(ros_graph, make_node):
    node = make_node(value=0.2)
    received = activations_of(ros_graph, node.name)
    override = ros_graph.publisher(Activation, f"cognitive_node/{node.name}/override_activation")
    stamp = ros_graph.client_node.get_clock().now().to_msg()

    def step():
        override.publish(activation_msg("process", 0.9, "Process", stamp))
        return any(msg.activation == pytest.approx(0.9) for msg in received)

    ros_graph.wait_for(step, timeout=TIMEOUT, period=0.05, message="overridden activation")


# NODE-1: the base class manages the node's links to other nodes


@pytest.mark.req("NODE-1", "SW-4")
def test_add_neighbor_service_links_the_node_to_the_neighbor_activation(ros_graph, make_node):
    a = FakeNeighbor(ros_graph, unique("a"))
    node = make_node(value=0.1)
    received = activations_of(ros_graph, node.name)

    response = ros_graph.call(
        AddNeighbor, f"cognitive_node/{node.name}/add_neighbor", neighbor_name=a.name, neighbor_type="PNode"
    )
    assert response.added
    info = ros_graph.call(GetInformation, f"cognitive_node/{node.name}/get_information")
    assert list(info.neighbors_name) == [a.name]
    assert list(info.neighbors_type) == ["PNode"]

    feed_until(
        ros_graph, [(a, 0.6)], lambda: any(m.activation == pytest.approx(0.6) for m in received), "0.6"
    )


@pytest.mark.req("NODE-1", "SW-4")
def test_delete_neighbor_service_unlinks_the_node_from_the_neighbor(ros_graph, make_node):
    a = FakeNeighbor(ros_graph, unique("a"))
    node = make_node(value=0.1, neighbors=[neighbor(a.name, "PNode")])
    received = activations_of(ros_graph, node.name)
    feed_until(
        ros_graph, [(a, 0.6)], lambda: any(m.activation == pytest.approx(0.6) for m in received), "0.6"
    )

    response = ros_graph.call(
        DeleteNeighbor,
        f"cognitive_node/{node.name}/delete_neighbor",
        neighbor_name=a.name,
        neighbor_type="PNode",
    )
    assert response.deleted
    info = ros_graph.call(GetInformation, f"cognitive_node/{node.name}/get_information")
    assert list(info.neighbors_name) == []
    assert node.activation_inputs == {}
    # Without inputs, the node goes back to its own activation and ignores its former neighbour
    received.clear()
    feed_until(
        ros_graph, [(a, 0.6)], lambda: len(received) > 5, "activations after the neighbour is deleted"
    )
    assert received[-1].activation == pytest.approx(0.1)


@pytest.mark.req("NODE-1")
def test_perception_neighbors_are_links_without_activation_input(ros_graph, make_node):
    node = make_node(value=0.3, neighbors=[neighbor("camera", "Perception")])
    info = ros_graph.call(GetInformation, f"cognitive_node/{node.name}/get_information")
    assert list(info.neighbors_name) == ["camera"]
    assert node.activation_inputs == {}


@pytest.mark.req("NODE-1")
@pytest.mark.xfail(
    strict=True,
    reason="Known defect: tareas_pendientes.md §1 #35: delete_neighbor answers deleted=False when the deleted "
    "neighbour is followed by two or more neighbours",
)
def test_delete_neighbor_answers_deleted_for_the_first_of_three_neighbors(ros_graph, make_node):
    names = [unique("a"), unique("b"), unique("c")]
    node = make_node(neighbors=[neighbor(name, "PNode") for name in names])

    response = ros_graph.call(
        DeleteNeighbor,
        f"cognitive_node/{node.name}/delete_neighbor",
        neighbor_name=names[0],
        neighbor_type="PNode",
    )
    info = ros_graph.call(GetInformation, f"cognitive_node/{node.name}/get_information")
    assert list(info.neighbors_name) == names[1:]  # the neighbour is deleted...
    assert response.deleted  # ...but the answer says it was not


# NODE-1: the base class holds the node's metacognitive parameters


@pytest.mark.req("NODE-1", "NODE-4")
def test_activation_message_carries_the_metacognitive_parameters(ros_graph, make_node):
    node = make_node(value=0.5)
    node.metacognitive_params["confidence"] = 0.75
    received = activations_of(ros_graph, node.name)

    def has_confidence():
        return any(
            list(m.metacognitive_params.parameter_names) == ["confidence"]
            and m.metacognitive_params.parameter_values[0] == pytest.approx(0.75)
            for m in received
        )

    ros_graph.wait_for(has_confidence, timeout=TIMEOUT, message="confidence 0.75 in the activation")


@pytest.mark.req("NODE-1")
def test_metacognitive_parameters_of_the_neighbors_reach_the_node(ros_graph, make_node):
    a = FakeNeighbor(ros_graph, unique("a"))
    b = FakeNeighbor(ros_graph, unique("b"))
    node = make_node(
        cls=MinConfidenceNode, neighbors=[neighbor(a.name, "PNode"), neighbor(b.name, "WorldModel")]
    )
    received = activations_of(ros_graph, node.name)

    feed_until(
        ros_graph,
        [(a, 1.0), (b, 1.0)],
        lambda: any(
            m.metacognitive_params.parameter_values
            and m.metacognitive_params.parameter_values[0] == pytest.approx(0.4)
            for m in received
        ),
        "confidence min(0.9, 0.4)",
        confidences={a.name: 0.9, b.name: 0.4},
    )


# NODE-4: every node publishes its activation, with its metacognitive parameters, and provides
# information about its state on request


@pytest.mark.req("NODE-4", "SW-4")
def test_get_information_reports_name_type_activation_and_neighbors(ros_graph, make_node):
    drive = FakeNeighbor(ros_graph, unique("drive"), "Drive")
    node = make_node(
        node_type="Goal", neighbors=[neighbor("camera", "Perception"), neighbor(drive.name, "Drive")]
    )
    received = activations_of(ros_graph, node.name)
    feed_until(ros_graph, [(drive, 0.25)], lambda: bool(received), "first activation")

    info = ros_graph.call(GetInformation, f"cognitive_node/{node.name}/get_information")
    assert info.node_name == node.name
    assert info.node_type == "Goal"
    assert info.current_activation == pytest.approx(0.25)
    assert list(info.neighbors_name) == ["camera", drive.name]
    assert list(info.neighbors_type) == ["Perception", "Drive"]


@pytest.mark.req("NODE-4", "SW-4")
def test_get_confidence_answers_the_confidence_of_the_node(ros_graph, make_node):
    node = make_node(confidence=0.6)
    response = ros_graph.call(GetConfidence, f"cognitive_node/{node.name}/get_confidence")
    assert response.confidence == pytest.approx(0.6)


@pytest.mark.req("NODE-4", "SW-4")
def test_get_activation_answers_the_activation_of_the_node(ros_graph, make_node):
    node = make_node(value=0.35)
    received = activations_of(ros_graph, node.name)
    ros_graph.wait_for(lambda: bool(received), timeout=TIMEOUT, message="first activation")

    response = ros_graph.call(GetActivation, f"cognitive_node/{node.name}/get_activation")
    assert list(response.activation) == [pytest.approx(0.35)]


@pytest.mark.req("NODE-4", "SW-4")
def test_set_activation_topic_stops_and_resumes_the_publication(ros_graph, make_node):
    node = make_node(value=0.5)
    received = activations_of(ros_graph, node.name)
    ros_graph.wait_for(lambda: bool(received), timeout=TIMEOUT, message="first activation")

    response = ros_graph.call(
        SetActivationTopic, f"cognitive_node/{node.name}/set_activation_topic", activation_topic=False
    )
    assert response.activation_topic is False
    time.sleep(0.3)  # messages already on their way
    received.clear()
    time.sleep(0.5)
    assert received == []

    ros_graph.call(
        SetActivationTopic, f"cognitive_node/{node.name}/set_activation_topic", activation_topic=True
    )
    ros_graph.wait_for(lambda: bool(received), timeout=TIMEOUT, message="activations after resuming")


# NODE-4 on real knowledge elements: a need/mission (RobotPurpose) built from cognitive_nodes


@pytest.fixture
def robot_purpose(ros_graph):
    from cognitive_nodes.robot_purpose import RobotPurpose

    node = RobotPurpose(name=unique("purpose"), weight=0.8, purpose_type="Need")
    ros_graph.add(node)
    ros_graph.call(GetInformation, f"cognitive_node/{node.name}/get_information", timeout=TIMEOUT)
    return node


@pytest.mark.req("NODE-4", "NODE-1")
def test_real_robot_purpose_publishes_its_activation_and_metacognitive_parameters(ros_graph, robot_purpose):
    received = activations_of(ros_graph, robot_purpose.name)
    ros_graph.wait_for(lambda: len(received) >= 3, timeout=TIMEOUT, message="purpose activations")
    msg = received[-1]
    assert msg.node_name == robot_purpose.name
    assert msg.node_type == "RobotPurpose"
    assert msg.activation == pytest.approx(0.8)
    assert list(msg.metacognitive_params.parameter_names) == ["confidence"]

    info = ros_graph.call(GetInformation, f"cognitive_node/{robot_purpose.name}/get_information")
    assert (info.node_name, info.node_type) == (robot_purpose.name, "RobotPurpose")
    assert info.current_activation == pytest.approx(0.8)


@pytest.mark.req("NODE-4")
@pytest.mark.xfail(
    strict=True,
    reason="Known defect: tareas_pendientes.md §1 #11: get_confidence raises NotImplementedError in "
    "almost every node type",
)
def test_real_robot_purpose_answers_its_confidence_on_request(ros_graph, robot_purpose):
    response = ros_graph.call(
        GetConfidence, f"cognitive_node/{robot_purpose.name}/get_confidence", timeout=3.0
    )
    assert 0.0 <= response.confidence <= 1.0


@pytest.mark.req("NODE-4")
@pytest.mark.xfail(
    strict=True,
    reason="Known defect: tareas_pendientes.md §1 #10 (revision_errores_codigo.md §4): get_activation "
    "returns float32[], but only P-nodes give a list",
)
def test_real_robot_purpose_answers_its_activation_on_request(ros_graph, robot_purpose):
    response = ros_graph.call(
        GetActivation, f"cognitive_node/{robot_purpose.name}/get_activation", timeout=3.0
    )
    assert list(response.activation) == [pytest.approx(0.8)]


# SW-4: nodes communicate through ROS 2 topics and services


BASE_SERVICES = {
    "get_activation": "cognitive_node_interfaces/srv/GetActivation",
    "get_confidence": "cognitive_node_interfaces/srv/GetConfidence",
    "get_information": "cognitive_node_interfaces/srv/GetInformation",
    "set_activation_topic": "cognitive_node_interfaces/srv/SetActivationTopic",
    "add_neighbor": "cognitive_node_interfaces/srv/AddNeighbor",
    "delete_neighbor": "cognitive_node_interfaces/srv/DeleteNeighbor",
    "duplicate_node": "cognitive_node_interfaces/srv/DuplicateNode",
}


@pytest.mark.req("SW-4", "NODE-1")
def test_base_class_offers_its_interface_as_ros_services_and_topics(ros_graph, make_node):
    node = make_node()
    client = ros_graph.client_node
    prefix = f"/cognitive_node/{node.name}/"

    def services():
        found = dict(client.get_service_names_and_types_by_node(node.get_name(), node.get_namespace()))
        return {name[len(prefix):]: types[0] for name, types in found.items() if name.startswith(prefix)}

    ros_graph.wait_for(lambda: set(BASE_SERVICES) <= set(services()), timeout=TIMEOUT, message="services")
    assert {name: services()[name] for name in BASE_SERVICES} == BASE_SERVICES

    publishers = dict(client.get_publisher_names_and_types_by_node(node.get_name(), node.get_namespace()))
    subscriptions = dict(client.get_subscriber_names_and_types_by_node(node.get_name(), node.get_namespace()))
    assert publishers[prefix + "activation"] == ["cognitive_node_interfaces/msg/Activation"]
    assert subscriptions[prefix + "override_activation"] == ["cognitive_node_interfaces/msg/Activation"]


@pytest.mark.req("SW-4", "NODE-1")
def test_linked_nodes_activate_each_other_through_their_activation_topics(ros_graph, make_node):
    source = make_node(value=0.9)
    target = make_node(neighbors=[neighbor(source.name, "Drive")])
    received = activations_of(ros_graph, target.name)

    ros_graph.wait_for(
        lambda: any(m.activation == pytest.approx(0.9) for m in received),
        timeout=TIMEOUT,
        message="target activation following its source",
    )
    source.value = 0.4
    ros_graph.wait_for(
        lambda: received[-1].activation == pytest.approx(0.4),
        timeout=TIMEOUT,
        message="target activation following the new value of its source",
    )
