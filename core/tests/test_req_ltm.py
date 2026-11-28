"""
Requirement tests of the Long-Term Memory (specification sections 3.1 and 4.2): LTM-1, MW-3 and MW-6.

The LTM (``core.ltm.LTM``) is a real ROS node spinning in the background executor of the ``ros_graph``
fixture, and the test talks to it only through its services and its ``state`` topic. When the LTM has to
call a cognitive node (to add or delete a neighbour), the node is a real ``CognitiveNode``: ``ProductNode``
is a minimal concrete subclass that only adds how its activation is combined. Nodes are registered in the
LTM as the execution node does (``ExecutionNode.register_in_ltm``): ``add_node`` with
``ltm_registration_data()`` and then ``apply_neighbors`` with the neighbours that the LTM assigns, before
the node starts spinning. The execution node itself is not used, because it needs the Commander.
"""

import inspect
import itertools
import os
import time

import pytest
import yaml

from cognitive_node_interfaces.msg import Activation
from cognitive_node_interfaces.srv import GetInformation
from core.cognitive_node import CognitiveNode, neighbors_from_lists
from core.ltm import LTM
from core_interfaces.srv import (
    AddNodeToLTM,
    AllocateDuplicateName,
    DeleteNodeFromLTM,
    GetNodeFromLTM,
    ReplaceNodeFromLTM,
    SetChangesTopic,
    UpdateNeighbor,
)
from std_msgs.msg import String

TIMEOUT = 15.0
LTM_TYPES = {
    "RobotPurpose", "Drive", "Goal", "Perception", "PNode", "CNode", "WorldModel", "UtilityModel", "Policy"
}
_counter = itertools.count()


def unique(prefix):
    """A node name not used before in this process (the ROS graph keeps destroyed names for a while)."""
    return f"{prefix}_{os.getpid()}_{next(_counter)}"


class ProductNode(CognitiveNode):
    """Minimal concrete cognitive node: product of the activations of its neighbours, or a fixed value."""

    def __init__(self, name, node_type="CNode", value=0.0, **params):
        super().__init__(name, "test_req_ltm.ProductNode", node_type=node_type, **params)
        self.value = value

    def calculate_activation(self, perception=None, activation_list=None):
        if activation_list:
            self.calculate_activation_prod(activation_list)
        else:
            self.activation.activation = float(self.value)
            self.activation.timestamp = self.get_clock().now().to_msg()
        return self.activation


class Ltm:
    """The LTM under test and the calls of its services from the client node."""

    def __init__(self, graph):
        self.graph = graph
        self.id = 4100 + next(_counter)  # a new LTM name in every test
        self.name = f"ltm_{self.id}"
        self.node = graph.add(LTM(self.id))
        self.call(GetNodeFromLTM, "get_node", name="", timeout=TIMEOUT)

    def call(self, srv_type, service, timeout=TIMEOUT, **fields):
        return self.graph.call(srv_type, f"{self.name}/{service}", timeout=timeout, **fields)

    def add(self, name, node_type, neighbors=(), activation=0.0):
        data = yaml.dump({"activation": activation, "activation_timestamp": 0, "neighbors": list(neighbors)})
        return self.call(AddNodeToLTM, "add_node", name=name, node_type=node_type, data=data)

    def get(self, name=""):
        """The data of a node, or the whole registry with an empty name (None if the node does not exist)."""
        data = self.call(GetNodeFromLTM, "get_node", name=name).data
        return yaml.safe_load(data) if data else None

    def neighbors_of(self, name):
        return self.get(name)["neighbors"]

    def delete(self, name):
        return self.call(DeleteNodeFromLTM, "delete_node", name=name).deleted

    def link(self, node_name, neighbor_name, add=True):
        response = self.call(
            UpdateNeighbor, "update_neighbor", node_name=node_name, neighbor_name=neighbor_name, operation=add
        )
        return response.success

    def register(self, node):
        """Register a cognitive node as the execution node does, and then start spinning it."""
        response = self.call(
            AddNodeToLTM,
            "add_node",
            name=node.name,
            node_type=node.node_type,
            data=node.ltm_registration_data(),
        )
        node.apply_neighbors(neighbors_from_lists(response.neighbors_name, response.neighbors_type))
        self.graph.add(node)
        self.graph.call(GetInformation, f"cognitive_node/{node.name}/get_information", timeout=TIMEOUT)
        return response


@pytest.fixture
def ltm(ros_graph):
    return Ltm(ros_graph)


@pytest.fixture
def make_node(ltm):
    def factory(name=None, node_type="CNode", **params):
        return ProductNode(name or unique(node_type.lower()), node_type=node_type, LTM_id=ltm.name, **params)

    return factory


def edge(name, node_type):
    return {"name": name, "node_type": node_type}


def information(graph, node):
    return graph.call(GetInformation, f"cognitive_node/{node.name}/get_information")


# LTM-1: the LTM is a directed graph whose vertices are the knowledge elements (needs and missions, drives,
# goals, perceptions, P-nodes, C-nodes, world models, utility models and policies) and whose edges are the
# links through which they activate each other; elements are connected mainly through C-nodes


KNOWLEDGE_ELEMENT_CLASSES = {
    "RobotPurpose": ("cognitive_nodes.robot_purpose", "RobotPurpose"),  # needs and missions
    "Drive": ("cognitive_nodes.drive", "Drive"),
    "Goal": ("cognitive_nodes.goal", "Goal"),
    "Perception": ("cognitive_nodes.perception", "Perception"),
    "PNode": ("cognitive_nodes.pnode", "PNode"),
    "CNode": ("cognitive_nodes.cnode", "CNode"),
    "WorldModel": ("cognitive_nodes.world_model", "WorldModel"),
    "UtilityModel": ("cognitive_nodes.utility_model", "UtilityModel"),
    "Policy": ("cognitive_nodes.policy", "Policy"),
}


@pytest.mark.req("LTM-1", "MW-3")
def test_ltm_has_one_category_per_knowledge_element_type(ltm):
    assert set(ltm.get()) == LTM_TYPES


@pytest.mark.req("LTM-1")
@pytest.mark.parametrize("node_type", sorted(KNOWLEDGE_ELEMENT_CLASSES))
def test_each_knowledge_element_class_is_registered_under_its_ltm_category(node_type):
    module_name, class_name = KNOWLEDGE_ELEMENT_CLASSES[node_type]
    cls = getattr(pytest.importorskip(module_name), class_name)
    assert issubclass(cls, CognitiveNode)
    assert inspect.signature(cls.__init__).parameters["node_type"].default == node_type
    assert node_type in LTM_TYPES


@pytest.mark.req("LTM-1", "MW-6")
def test_links_are_directed_edges(ltm, make_node):
    source = make_node(node_type="Drive")
    target = make_node(node_type="Goal")
    ltm.register(source)
    ltm.register(target)

    assert ltm.link(target.name, source.name)
    assert ltm.neighbors_of(target.name) == [edge(source.name, "Drive")]
    assert ltm.neighbors_of(source.name) == []


@pytest.mark.req("LTM-1")
def test_edges_of_the_ltm_are_the_links_through_which_nodes_activate_each_other(ros_graph, ltm, make_node):
    source = make_node(node_type="Drive", value=0.9)
    target = make_node(node_type="Goal")
    ltm.register(source)
    ltm.register(target)
    received = ros_graph.subscribe(Activation, f"cognitive_node/{target.name}/activation")

    assert ltm.link(target.name, source.name)
    # The LTM tells the node about its new neighbour, and the node starts listening to its activation
    info = information(ros_graph, target)
    assert (list(info.neighbors_name), list(info.neighbors_type)) == ([source.name], ["Drive"])
    ros_graph.wait_for(
        lambda: any(m.activation == pytest.approx(0.9) for m in received),
        timeout=TIMEOUT,
        message="activation of the target following its source",
    )


@pytest.mark.req("LTM-1", "MW-3")
def test_c_node_vertex_connects_a_world_model_a_goal_and_a_pnode(ltm):
    links = [edge("wm", "WorldModel"), edge("goal", "Goal"), edge("pnode", "PNode")]
    for name, node_type in [("wm", "WorldModel"), ("goal", "Goal"), ("pnode", "PNode")]:
        ltm.add(name, node_type, neighbors=[edge("camera", "Perception")])
    assert ltm.add("cnode", "CNode", neighbors=links).added

    assert ltm.neighbors_of("cnode") == links
    assert ltm.get()["CNode"]["cnode"]["neighbors"] == links


@pytest.mark.req("LTM-1", "MW-6")
@pytest.mark.parametrize("node_type", ["PNode", "WorldModel", "Policy"])
def test_nodes_registered_without_links_are_linked_to_the_perceptions(ros_graph, ltm, make_node, node_type):
    ltm.add("camera", "Perception")
    ltm.add("arm", "Perception")
    node = make_node(node_type=node_type)

    response = ltm.register(node)
    assert list(response.neighbors_name) == ["camera", "arm"]
    assert list(response.neighbors_type) == ["Perception", "Perception"]
    assert ltm.neighbors_of(node.name) == [edge("camera", "Perception"), edge("arm", "Perception")]
    info = information(ros_graph, node)
    assert list(info.neighbors_name) == ["camera", "arm"]


@pytest.mark.req("LTM-1", "MW-6")
@pytest.mark.parametrize("node_type", ["Goal", "Drive", "CNode", "UtilityModel", "RobotPurpose"])
def test_other_nodes_registered_without_links_get_no_default_links(ltm, node_type):
    ltm.add("camera", "Perception")
    response = ltm.add("node", node_type)
    assert response.added
    assert list(response.neighbors_name) == []
    assert ltm.neighbors_of("node") == []


@pytest.mark.req("LTM-1", "MW-6")
@pytest.mark.xfail(
    strict=True,
    reason="Known defect: tareas_pendientes.md §1 #9: when a node is deleted, the LTM does not update "
    "the nodes linked to it",
)
def test_deleting_a_node_removes_its_incoming_edges(ltm):
    ltm.add("pnode", "PNode", neighbors=[edge("camera", "Perception")])
    ltm.add("cnode", "CNode", neighbors=[edge("pnode", "PNode"), edge("goal", "Goal")])

    assert ltm.delete("pnode")
    assert ltm.neighbors_of("cnode") == [edge("goal", "Goal")]


# MW-3: the LTM is a core node that keeps the registry of the existing cognitive nodes, organized by
# type, together with their links; it can be queried and publishes its state


@pytest.mark.req("MW-3", "LTM-1")
def test_registry_is_organized_by_type_and_keeps_the_links(ltm):
    ltm.add("camera", "Perception")
    ltm.add("drive", "Drive")
    ltm.add("goal", "Goal", neighbors=[edge("drive", "Drive")])
    ltm.add("pnode", "PNode")

    registry = ltm.get()
    assert set(registry["Perception"]) == {"camera"}
    assert set(registry["Drive"]) == {"drive"}
    assert set(registry["Goal"]) == {"goal"}
    assert registry["Goal"]["goal"]["neighbors"] == [edge("drive", "Drive")]
    assert registry["PNode"]["pnode"]["neighbors"] == [edge("camera", "Perception")]
    assert registry["CNode"] == {} and registry["Policy"] == {}


@pytest.mark.req("MW-3", "MW-6")
def test_registry_can_be_queried_by_node_name(ltm):
    ltm.add("goal", "Goal", neighbors=[edge("drive", "Drive")], activation=0.4)

    data = ltm.get("goal")
    assert data["neighbors"] == [edge("drive", "Drive")]
    assert data["activation"] == pytest.approx(0.4)
    assert ltm.get("missing") is None


@pytest.mark.req("MW-3", "MW-6")
def test_registration_data_of_a_real_node_is_kept_in_the_registry(ltm, make_node):
    node = make_node(node_type="Goal", value=0.5)
    node.apply_neighbors([edge("drive", "Drive")])
    ltm.register(node)

    data = ltm.get(node.name)
    assert data["neighbors"] == [edge("drive", "Drive")]
    assert "activation" in data and "activation_timestamp" in data
    assert node.name in ltm.get()["Goal"]


@pytest.fixture
def state(ros_graph):
    return ros_graph.subscribe(String, "state")


def wait_for_state(graph, state, condition, message):
    graph.wait_for(
        lambda: any(condition(yaml.safe_load(msg.data)) for msg in state), TIMEOUT, message=message
    )


@pytest.mark.req("MW-3", "MW-6")
def test_ltm_publishes_its_state_when_the_changes_topic_is_enabled(ros_graph, ltm, state):
    ltm.add("goal", "Goal")
    ros_graph.wait_for(lambda: ltm.node.count_subscribers("state") > 0, TIMEOUT, message="subscription")

    response = ltm.call(SetChangesTopic, "set_changes_topic", changes_topic=True)
    assert response.changes_topic is True
    wait_for_state(ros_graph, state, lambda registry: registry == ltm.get(), "the registry in the state")


@pytest.mark.req("MW-3", "MW-6")
def test_ltm_does_not_publish_its_state_while_the_changes_topic_is_disabled(ros_graph, ltm, state):
    ros_graph.wait_for(lambda: ltm.node.count_subscribers("state") > 0, TIMEOUT, message="subscription")
    ltm.add("goal", "Goal")
    ltm.delete("goal")
    time.sleep(0.5)
    assert state == []


# MW-6: the LTM offers operations to add, delete and query nodes, and to publish its changes


@pytest.mark.req("MW-6")
def test_add_node_adds_a_new_node_and_refuses_an_existing_one(ltm):
    assert ltm.add("goal", "Goal", activation=0.1).added
    assert not ltm.add("goal", "Goal", activation=0.9).added
    assert ltm.get("goal")["activation"] == pytest.approx(0.1)
    assert set(ltm.get()["Goal"]) == {"goal"}


@pytest.mark.req("MW-6")
def test_delete_node_deletes_an_existing_node_only(ltm):
    ltm.add("goal", "Goal")
    ltm.add("drive", "Drive")

    assert ltm.delete("goal")
    assert ltm.get("goal") is None
    assert ltm.get("drive") is not None
    assert not ltm.delete("goal")
    assert not ltm.delete("missing")


@pytest.mark.req("MW-6", "SW-4")
def test_node_removes_itself_from_the_ltm_through_the_ltm_service(ros_graph, ltm, make_node):
    node = make_node(node_type="Goal")
    ltm.register(node)

    task = ros_graph.executor.create_task(node.remove_from_LTM())
    ros_graph.wait_for(task.done, TIMEOUT, message="remove_from_LTM")
    assert task.result() is True
    assert ltm.get(node.name) is None


@pytest.mark.req("MW-6", "LTM-1")
def test_update_neighbor_removes_a_link_in_the_ltm_and_in_the_node(ros_graph, ltm, make_node):
    source = make_node(node_type="Drive")
    target = make_node(node_type="Goal")
    ltm.register(source)
    ltm.register(target)
    assert ltm.link(target.name, source.name)

    assert ltm.link(target.name, source.name, add=False)
    assert ltm.neighbors_of(target.name) == []
    ros_graph.wait_for(lambda: target.neighbors == [], TIMEOUT, message="neighbour deleted in the node")
    assert target.activation_inputs == {}


@pytest.mark.req("MW-6")
def test_update_neighbor_refuses_unknown_nodes_and_repeated_operations(ltm, make_node):
    source = make_node(node_type="Drive")
    target = make_node(node_type="Goal")
    ltm.register(source)
    ltm.register(target)

    assert not ltm.link(target.name, "missing")
    assert not ltm.link("missing", source.name)
    assert not ltm.link(target.name, source.name, add=False)  # not a neighbour yet
    assert ltm.link(target.name, source.name)
    assert not ltm.link(target.name, source.name)  # already a neighbour
    assert ltm.neighbors_of(target.name) == [edge(source.name, "Drive")]


@pytest.mark.req("MW-6", "SW-4")
def test_node_links_itself_to_another_through_the_ltm_service(ros_graph, ltm, make_node):
    source = make_node(node_type="Drive")
    target = make_node(node_type="Goal")
    ltm.register(source)
    ltm.register(target)

    task = ros_graph.executor.create_task(target.add_neighbor_client(target.name, source.name))
    ros_graph.wait_for(task.done, TIMEOUT, message="add_neighbor_client")
    assert task.result().success
    assert ltm.neighbors_of(target.name) == [edge(source.name, "Drive")]
    assert target.neighbors == [edge(source.name, "Drive")]


@pytest.mark.req("MW-6")
def test_ltm_publishes_each_change_while_the_changes_topic_is_enabled(ros_graph, ltm, make_node, state):
    source = make_node(node_type="Drive")
    target = make_node(node_type="Goal")
    ltm.register(source)
    ros_graph.wait_for(lambda: ltm.node.count_subscribers("state") > 0, TIMEOUT, message="subscription")
    ltm.call(SetChangesTopic, "set_changes_topic", changes_topic=True)

    ltm.register(target)
    wait_for_state(ros_graph, state, lambda r: target.name in r["Goal"], "state after add_node")

    assert ltm.link(target.name, source.name)
    wait_for_state(
        ros_graph,
        state,
        lambda r: r["Goal"].get(target.name, {}).get("neighbors") == [edge(source.name, "Drive")],
        "state after update_neighbor",
    )

    assert ltm.delete(source.name)
    wait_for_state(ros_graph, state, lambda r: source.name not in r["Drive"], "state after delete_node")


@pytest.mark.req("MW-6")
def test_allocate_duplicate_name_reserves_free_names_of_a_family(ltm):
    ltm.add("goal_dup_1", "Goal")

    names = [ltm.call(AllocateDuplicateName, "allocate_duplicate_name", root_name="goal") for _ in range(3)]
    assert all(response.allocated for response in names)
    assert [response.duplicate_name for response in names] == ["goal_dup_0", "goal_dup_2", "goal_dup_3"]


@pytest.mark.req("MW-6")
@pytest.mark.xfail(
    strict=True, reason="Known defect: tareas_pendientes.md §1 #8: replace_node keeps the old name"
)
def test_replace_node_stores_the_node_under_its_new_name(ltm):
    ltm.add("goal", "Goal", activation=0.1)
    data = yaml.dump({"activation": 0.5, "activation_timestamp": 0, "neighbors": []})

    response = ltm.call(
        ReplaceNodeFromLTM, "replace_node", name="goal", new_name="goal_v2", node_type="Goal", data=data
    )
    assert response.replaced
    assert ltm.get("goal_v2") is not None
    assert ltm.get("goal") is None


@pytest.mark.req("MW-6")
def test_replace_node_refuses_a_missing_node_or_a_taken_name(ltm):
    ltm.add("goal", "Goal")
    ltm.add("other", "Goal")
    data = yaml.dump({"activation": 0.5, "activation_timestamp": 0, "neighbors": []})

    def replace(name, new_name):
        return ltm.call(
            ReplaceNodeFromLTM, "replace_node", name=name, new_name=new_name, node_type="Goal", data=data
        ).replaced

    assert not replace("missing", "goal_v2")
    assert not replace("goal", "other")


@pytest.mark.req("MW-6", "MW-3")
@pytest.mark.xfail(
    strict=True,
    reason="Known defect: tareas_pendientes.md §1 #33: add_node accepts a name already registered under another type",
)
def test_add_node_refuses_a_name_registered_under_another_type(ltm):
    assert ltm.add("node", "Goal").added
    assert not ltm.add("node", "Drive").added


@pytest.mark.req("MW-6")
@pytest.mark.xfail(
    strict=True,
    reason="Known defect: tareas_pendientes.md §1 #34: add_node with a type outside the LTM categories raises "
    "KeyError in the callback and never answers",
)
def test_add_node_refuses_an_unknown_node_type(ltm):
    data = yaml.dump({"activation": 0.0, "activation_timestamp": 0, "neighbors": []})
    response = ltm.call(AddNodeToLTM, "add_node", timeout=3.0, name="need", node_type="Need", data=data)
    assert not response.added
