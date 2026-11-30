"""
Requirement tests of the execution middleware (specification sections 4.1 and 4.2): MW-1, MW-2, MW-4,
MW-5, SW-2, SW-3 and SW-5.

The tests start the real system as the launch files of the experiments do (e.g. ``sim2D_launch.py``):
the LTM (``ltm 0``) and the Commander (``commander``) run as separate processes, a client calls
``commander/load_config`` with a commander configuration, and the Commander spawns the execution nodes
as its child processes. The test process only has a client node: it calls the ROS services of the
Commander (as any client of the architecture), and checks the results through the services of the LTM
and of the cognitive nodes, the ROS graph and the console output of the processes, which tells which
execution node hosts each cognitive node.

The Commander runs in a subprocess, not in the test process, because:

- it spawns the execution nodes with the ``forkserver`` start method, which would import the pytest
  ``__main__`` in every execution node;
- several of its error paths call ``rclpy.shutdown()`` or crash its executor, which would break the
  ROS context of the test process;
- killing the process groups of the subprocesses stops every execution node in the teardown.

At most one system runs at a time (the names of their services are global). The tests say which system
they share with ``on(<key>)`` (``five``: ``commander.yaml``; ``three``: three single-threaded execution
nodes; ``threaded``: ``commander_threaded.yaml``), and pytest groups the tests of each key so that each
system is started once. The rest of the tests get a system of their own, with one execution node: they
check defects that crash an execution node or the Commander.

Run the tests with a ``ROS_DOMAIN_ID`` of their own if other ROS 2 programs may be running.
"""

import itertools
import os
import re
import signal
import subprocess
import sys
import time
from collections import Counter

import numpy as np
import pytest
import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from rclpy.qos import QoSProfile, ReliabilityPolicy

from cognitive_node_interfaces.msg import Activation
from cognitive_node_interfaces.srv import AddPoints, DuplicateNode, GetInformation, SendSpace
from conftest import RosGraph
from core.container import Container
from core.execution_node import EXECUTION_NODE_READY_TOPIC, EXECUTION_NODE_SERVICES
from std_msgs.msg import String
from core_interfaces.srv import (
    CreateNode,
    DeleteExecutionNode,
    DeleteNode,
    GetNodeFromLTM,
    LoadConfig,
    LoadNode,
    MoveCognitiveNodeToExecutionNode,
    ReadNode,
    SaveConfig,
    SaveNode,
)

CORE_LIB = os.path.join(get_package_prefix("core"), "lib", "core")
CONFIG_DIR = os.path.join(get_package_share_directory("core"), "config")

# Small, fast cognitive nodes (their modules do not import torch)
PURPOSE = "cognitive_nodes.robot_purpose.RobotPurpose"
DRIVE = "dummy_nodes.dummy_drive.DriveDummy"
CNODE = "cognitive_nodes.cnode.CNode"
PNODE = "cognitive_nodes.pnode.PNode"
POINT_SPACE = "cognitive_nodes.space.ClosestPointBasedSpace"

START_TIMEOUT = 60.0  # Start of the processes and load of the commander configuration
CALL_TIMEOUT = 20.0
DEFECT_TIMEOUT = 5.0  # Calls that a known defect leaves without an answer
STOP_TIMEOUT = 10.0
WARM_UP = 0.3  # Wait after discovering a service, so that the server also discovers the new client

COMMANDER_INITIAL_SERVICES = {
    "/commander/load_config", "/commander/add_executor", "/commander/delete_executor", "/commander/kill",
}
COMMANDER_CONFIGURED_SERVICES = {
    "/commander/create", "/commander/read", "/commander/delete", "/commander/save", "/commander/load",
    "/commander/save_config", "/commander/load_experiment", "/commander/move_cognitive_node_to",
    "/commander/stop_execution",
}

# Console output of the commander and the execution nodes
LAUNCHED = re.compile(r"Adding new execution node with id (\d+) and PID (\d+)\.")
CONFIGURED = "[commander]: Configuring Services"
HOSTING_EVENT = re.compile(
    r"\[execution_node_(\d+)\]: (Added node|Loaded node|Deleted node): (\S+?)\.?$", re.MULTILINE
)
EXECUTOR = re.compile(
    r"\[execution_node_(\d+)\]: Creating (?:(events) executor \(requested threads: (\d+)\)"
    r"|(multi)-threaded executor with (\d+) threads|(single)-threaded executor)"
)

_names = itertools.count()


def unique(prefix):
    """A node name that no other test uses."""
    return f"{prefix}_{next(_names)}"


def group_members(pgid):
    """PIDs of the live (not zombie) processes of a process group."""
    pids = []
    for entry in os.listdir("/proc"):
        if not entry.isdigit():
            continue
        try:
            with open(f"/proc/{entry}/stat") as stat_file:
                fields = stat_file.read().rsplit(")", 1)[1].split()
        except OSError:
            continue
        if int(fields[2]) == pgid and fields[0] != "Z":
            pids.append(int(entry))
    return pids


def spawn(args, log, cwd):
    """Start a process in a session (and process group) of its own, with its output in a log file."""
    env = dict(
        os.environ,
        PYTHONUNBUFFERED="1",
        RCUTILS_LOGGING_BUFFERED_STREAM="0",
        RCUTILS_CONSOLE_OUTPUT_FORMAT="[{severity}] [{time}] [{name}]: {message}",
    )
    return subprocess.Popen(
        args, stdout=log, stderr=subprocess.STDOUT, cwd=cwd, env=env, start_new_session=True
    )


def stop_processes(processes):
    """Stop the process groups of the processes: SIGINT (as Ctrl-C) first, SIGKILL if they do not end."""
    groups = [process.pid for process in processes]
    for pgid in groups:
        try:
            os.killpg(pgid, signal.SIGINT)
        except ProcessLookupError:
            pass
    deadline = time.monotonic() + STOP_TIMEOUT
    while time.monotonic() < deadline and any(group_members(pgid) for pgid in groups):
        time.sleep(0.1)
    for pgid in groups:
        if group_members(pgid):
            try:
                os.killpg(pgid, signal.SIGKILL)
            except ProcessLookupError:
                pass
    for process in processes:
        try:
            process.wait(timeout=STOP_TIMEOUT)
        except subprocess.TimeoutExpired:
            pass


def write_experiment(path, nodes):
    """
    Write an experiment file with the given nodes.

    :param nodes: Dictionaries with the ``node_type`` of the node and the fields of its entry in the file.
    """
    data = {"LTM": {"Nodes": {}}}
    for node in nodes:
        node = dict(node)
        data["LTM"]["Nodes"].setdefault(node.pop("node_type"), []).append(node)
    path.write_text(yaml.safe_dump(data))
    return str(path)


def points_container(rows):
    container = Container("points", len(rows), "perception", labels=["x", "y"])
    container.push(np.asarray(rows, dtype=np.float64), timestamps=np.arange(len(rows), dtype=float))
    return container.to_msg()


class Graph(RosGraph):
    """A RosGraph whose clients wait a moment after discovering their service (see WARM_UP)."""

    def call(self, srv_type, service_name, request=None, timeout=CALL_TIMEOUT, **fields):
        key = (srv_type, service_name)
        if key not in self._clients:
            client = self.client_node.create_client(srv_type, service_name)
            self._clients[key] = client
            if not client.wait_for_service(timeout_sec=timeout):
                pytest.fail(f"Service {service_name} not available after {timeout} s")
            time.sleep(WARM_UP)
        return super().call(srv_type, service_name, request=request, timeout=timeout, **fields)

    def service_names(self):
        return {name for name, _ in self.client_node.get_service_names_and_types()}

    def node_names(self):
        return set(self.client_node.get_node_names())


class System:
    """An LTM and a Commander running as subprocesses, and a client node for the test."""

    def __init__(self, key, config, workdir):
        self.key = key
        self.config = config
        self.workdir = workdir
        self.log_path = workdir / "system.log"
        self._log = open(self.log_path, "a")
        self.graph = Graph()
        self.ltm = spawn([os.path.join(CORE_LIB, "ltm"), "0"], self._log, workdir)
        self.commander = spawn([os.path.join(CORE_LIB, "commander")], self._log, workdir)
        self.services_before_config = set()
        try:
            self.graph.wait_for(
                lambda: COMMANDER_INITIAL_SERVICES | {"/ltm_0/get_node"} <= self.graph.service_names(),
                START_TIMEOUT,
                message="the services of the Commander and the LTM",
            )
            time.sleep(WARM_UP)
            self.services_before_config = self.graph.service_names()
            response = self.call(LoadConfig, "commander/load_config", timeout=START_TIMEOUT, file=config)
            assert response.loaded
        except BaseException:
            self.stop()
            raise

    def alive(self):
        return self.commander.poll() is None and self.ltm.poll() is None

    def stop(self):
        stop_processes([self.commander, self.ltm])
        self.graph.shutdown()
        self._log.close()

    # Services

    def call(self, srv_type, service_name, timeout=CALL_TIMEOUT, **fields):
        return self.graph.call(srv_type, service_name, timeout=timeout, **fields)

    def create(self, name, class_name, **parameters):
        return self.call(
            CreateNode, "commander/create", name=name, class_name=class_name,
            parameters=yaml.safe_dump(parameters) if parameters else "",
        )

    def delete(self, name):
        return self.call(DeleteNode, "commander/delete", name=name)

    def load_experiment(self, path):
        return self.call(LoadConfig, "commander/load_experiment", timeout=START_TIMEOUT, file=path)

    def info(self, name):
        return self.call(GetInformation, f"cognitive_node/{name}/get_information")

    def ltm_nodes(self):
        """The registry of the LTM: {node type: {node name: data}}."""
        return yaml.safe_load(self.call(GetNodeFromLTM, "ltm_0/get_node", name="").data)

    def ltm_type(self, name):
        """The type of a node in the LTM, or None if it is not registered."""
        for node_type, nodes in self.ltm_nodes().items():
            if name in nodes:
                return node_type
        return None

    # Console output

    def log(self):
        return self.log_path.read_text()

    def configured_execution_nodes(self):
        """Ids of the execution nodes created by load_config, in order."""
        log = self.log()
        return [ex for ex, _ in LAUNCHED.findall(log[: log.index(CONFIGURED)])]

    def launched(self):
        """{id: PID} of every execution node that the Commander has created."""
        return {ex: int(pid) for ex, pid in LAUNCHED.findall(self.log())}

    def hosts(self):
        """{node name: id of the execution node that hosts it} for the nodes that exist."""
        hosts = {}
        for ex, event, name in HOSTING_EVENT.findall(self.log()):
            if event == "Deleted node":
                hosts.pop(name, None)
            else:
                hosts[name] = ex
        return hosts

    def wait_hosted(self, name):
        self.graph.wait_for(lambda: name in self.hosts(), message=f"an execution node hosting {name}")
        return self.hosts()[name]

    def load_per_execution_node(self, ids):
        counts = Counter(self.hosts().values())
        return {ex: counts[ex] for ex in ids}


class SystemManager:
    """Keeps at most one system running, and starts the one that each test needs."""

    def __init__(self, tmp_path_factory):
        self.tmp_path_factory = tmp_path_factory
        self.configs_dir = tmp_path_factory.mktemp("commander_configs")
        self.current = None

    def config(self, key):
        name = key.split(":")[0]
        shipped = {"five": "commander.yaml", "threaded": "commander_threaded.yaml"}
        if name in shipped:
            return os.path.join(CONFIG_DIR, shipped[name])
        execution_nodes = {"single": 1, "three": 3}[name]
        path = self.configs_dir / f"{name}.yaml"
        path.write_text(yaml.safe_dump({"Commander": {"ExecutionNode": [{"threads": 1}] * execution_nodes}}))
        return str(path)

    def get(self, key, fresh=False):
        if self.current is not None and (fresh or self.current.key != key or not self.current.alive()):
            self.close()
        if self.current is None:
            workdir = self.tmp_path_factory.mktemp(key.replace(":", "_"))
            self.current = System(key, self.config(key), workdir)
        return self.current

    def close(self):
        if self.current is not None:
            self.current.stop()
            self.current = None
            time.sleep(0.5)  # Let the participants of the stopped processes leave the ROS graph


@pytest.fixture(scope="module")
def manager(ros_context, tmp_path_factory):
    manager = SystemManager(tmp_path_factory)
    yield manager
    manager.close()


# Keys of the systems shared by several tests. Each one has a module-scoped fixture of the same name,
# parametrized by on(key): pytest groups the tests by the parameters of module-scoped fixtures.
SHARED_SYSTEMS = ("five", "three", "threaded")


@pytest.fixture(scope="module")
def five(request):
    return request.param


@pytest.fixture(scope="module")
def three(request):
    return request.param


@pytest.fixture(scope="module")
def threaded(request):
    return request.param


def on(key):
    """The test runs on the shared system with this key."""
    def decorate(test):
        test = pytest.mark.parametrize(key, [key], indirect=True, scope="module")(test)
        return pytest.mark.usefixtures(key)(test)
    return decorate


@pytest.fixture
def system(manager, request):
    """The shared system of the test (see on), or a system of its own with one execution node."""
    params = getattr(request.node, "callspec", None)
    shared = [key for key in SHARED_SYSTEMS if params is not None and key in params.params]
    return manager.get(shared[0] if shared else f"single:{request.node.name}")


# MW-1: "Execution nodes host cognitive nodes. Each execution node can run single- or multi-threaded, the
# system can be distributed over several computers, and the load is balanced among the execution
# nodes." Implemented part: the Commander creates the execution nodes as processes on the same
# computer; they run with the events executor (ROS 2 Jazzy) or the single- or multi-threaded Python
# executors; new nodes go to the execution node with the fewest nodes. Distribution over several
# computers is not part of the current release.


@pytest.mark.req("MW-1")
@on("five")
def test_commander_creates_the_execution_nodes_as_processes_on_this_computer(system):
    ids = system.configured_execution_nodes()
    pids = system.launched()
    commander_group = os.getpgid(system.commander.pid)
    assert ids == ["1", "2", "3", "4", "5"]
    for ex in ids:
        assert pids[ex] != system.commander.pid
        assert pids[ex] in group_members(commander_group)  # A live process, started by the Commander
    system.graph.wait_for(
        lambda: {f"execution_node_{ex}" for ex in ids} <= system.graph.node_names(),
        message="the execution nodes in the ROS graph",
    )


@pytest.mark.req("MW-1")
@on("five")
def test_an_execution_node_hosts_the_node_created_through_the_commander(system):
    name = unique("purpose")
    assert system.create(name, PURPOSE, weight=0.7).created

    assert system.wait_hosted(name) in system.configured_execution_nodes()
    info = system.info(name)
    assert (info.node_name, info.node_type) == (name, "RobotPurpose")
    assert info.current_activation == pytest.approx(0.7)
    assert system.delete(name).deleted


@pytest.mark.req("MW-1")
@on("three")
def test_new_nodes_go_to_the_execution_node_with_the_fewest_nodes(system):
    ids = system.configured_execution_nodes()
    names = []
    for _ in range(2 * len(ids)):
        load = system.load_per_execution_node(ids)
        fewest = min(ids, key=lambda ex: (load[ex], int(ex)))  # Ties: the first execution node
        name = unique("balanced")
        assert system.create(name, PURPOSE).created
        assert system.wait_hosted(name) == fewest
        names.append(name)
    load = system.load_per_execution_node(ids)
    assert max(load.values()) - min(load.values()) <= 1

    # The place left by a deleted node is taken by the next new node
    freed = ids[1]
    victim = next(name for name in names if system.hosts()[name] == freed)
    assert system.delete(victim).deleted
    names.remove(victim)
    system.graph.wait_for(lambda: victim not in system.hosts(), message=f"{victim} deleted")
    assert min(ids, key=lambda ex: (system.load_per_execution_node(ids)[ex], int(ex))) == freed
    name = unique("balanced")
    assert system.create(name, PURPOSE).created
    assert system.wait_hosted(name) == freed
    for name in names + [name]:
        assert system.delete(name).deleted


def check_threads_of_the_execution_nodes(system, threads):
    """The execution nodes created by load_config use the threads of the commander configuration."""
    with open(system.config) as config_file:
        configured = [entry["threads"] for entry in yaml.safe_load(config_file)["Commander"]["ExecutionNode"]]
    assert set(configured) == {threads}
    executors = {match[0]: match for match in EXECUTOR.findall(system.log())}
    ids = system.configured_execution_nodes()
    assert len(ids) == len(configured)
    for ex in ids:
        _, events, requested, multi, multi_threads, single = executors[ex]
        if events:  # ROS 2 Jazzy and later: the events executor (single-threaded) is always used
            assert int(requested) == threads
        elif threads > 1:
            assert multi and int(multi_threads) == threads
        else:
            assert single


@pytest.mark.req("MW-1")
@on("five")
def test_execution_nodes_of_commander_yaml_run_single_threaded(system):
    check_threads_of_the_execution_nodes(system, threads=1)


@pytest.mark.req("MW-1")
@on("threaded")
def test_execution_nodes_of_commander_threaded_yaml_run_with_two_threads(system):
    check_threads_of_the_execution_nodes(system, threads=2)


@pytest.mark.req("MW-1")
@on("five")
@pytest.mark.parametrize(
    "threads, executor_message",
    [(1, "Creating single-threaded executor."), (2, "Creating multi-threaded executor with 2 threads.")],
)
def test_execution_node_hosts_nodes_with_the_python_executors(system, tmp_path, threads, executor_message):
    """
    The Python executors are the ones of the ROS 2 distributions without the events executor (Humble).

    The execution node is started as the Commander starts it (``create_execution_node``), in a process
    with the events executor disabled. Its services are called directly, as the Commander does.
    """
    ex = 90 + threads
    code = (
        "import core.execution_node as execution_node; execution_node.EventsExecutor = None; "
        f"execution_node.create_execution_node({ex}, {threads})"
    )
    log_path = tmp_path / "execution_node.log"
    # Same handshake as the Commander (CommanderNode.add_execution_node): the clients of every service exist
    # before the execution node starts, and the node is used only after it announces in the ready topic that
    # it has discovered them. Otherwise its first response may be lost (it answers before discovering the
    # response reader of the client) and the call never returns.
    graph = system.graph
    for service, srv_type in EXECUTION_NODE_SERVICES.items():
        service_name = f"execution_node_{ex}/{service}"
        graph._clients[(srv_type, service_name)] = graph.client_node.create_client(srv_type, service_name)
    announced = graph.subscribe(String, EXECUTION_NODE_READY_TOPIC)
    with open(log_path, "a") as log:
        process = spawn([sys.executable, "-c", code], log, tmp_path)
    try:
        graph.wait_for(lambda: any(msg.data == str(ex) for msg in announced), START_TIMEOUT,
                       message=f"execution node {ex} to announce that it is ready")
        name = unique("python_executor")
        response = system.call(
            CreateNode, f"execution_node_{ex}/create", timeout=START_TIMEOUT, name=name, class_name=PURPOSE,
            parameters=yaml.safe_dump({"weight": 0.4}),
        )
        assert response.created
        assert system.ltm_type(name) == "RobotPurpose"
        assert system.info(name).current_activation == pytest.approx(0.4)
        assert executor_message in log_path.read_text()

        assert system.call(DeleteNode, f"execution_node_{ex}/delete", name=name).deleted
        assert system.ltm_type(name) is None
    finally:
        stop_processes([process])


# MW-2: "A Commander node is the single entry point for creating, reading, deleting, saving, loading and
# relocating cognitive nodes, and for saving and loading complete configurations. Clients do not address
# execution nodes directly. Nodes can be added while the system runs." Implemented part: creating,
# reading, deleting, saving and loading individual nodes, and loading complete configurations, through
# the Commander only. Saving complete configurations, relocating nodes and removing execution nodes are
# not part of the current release (known defects #5, #6 and #7).


@pytest.mark.req("MW-2")
@on("three")
def test_commander_offers_the_node_services_once_the_configuration_is_loaded(system):
    assert COMMANDER_INITIAL_SERVICES <= system.services_before_config
    assert not COMMANDER_CONFIGURED_SERVICES & system.services_before_config
    system.graph.wait_for(
        lambda: COMMANDER_CONFIGURED_SERVICES <= system.graph.service_names(),
        message="the services added by load_config",
    )


@pytest.mark.req("MW-2")
@on("three")
@pytest.mark.xfail(strict=True, reason="Known defect: tareas_pendientes.md §1 #31: load_config answers loaded=True "
                   "when the file does not exist")
def test_commander_reports_a_missing_configuration_file(system, tmp_path):
    response = system.call(LoadConfig, "commander/load_config", file=str(tmp_path / "missing.yaml"))
    assert not response.loaded


@pytest.mark.req("MW-2")
@on("five")
def test_nodes_are_created_and_deleted_through_the_commander_only(system):
    """The client only calls commander/create and commander/delete: it never names an execution node."""
    name = unique("purpose")
    assert system.create(name, PURPOSE, weight=0.2).created
    assert system.ltm_type(name) == "RobotPurpose"
    assert system.info(name).node_name == name

    assert not system.create(name, PURPOSE).created  # The name is taken
    assert list(system.ltm_nodes()["RobotPurpose"]).count(name) == 1

    assert system.delete(name).deleted
    assert system.ltm_type(name) is None
    system.graph.wait_for(lambda: name not in system.graph.node_names(), message=f"{name} to disappear")
    assert not system.delete(name).deleted  # It does not exist any more


@pytest.mark.req("MW-2")
@on("five")
def test_reading_a_node_that_does_not_exist_returns_no_data(system):
    assert system.call(ReadNode, "commander/read", name=unique("missing")).data == ""


@pytest.mark.req("MW-2")
@pytest.mark.xfail(strict=True, reason="Known defect: tareas_pendientes.md §1 #28: commander/read of a cognitive "
                   "node crashes its execution node (yaml.dump of the activation timer)")
def test_reading_a_node_through_the_commander_returns_its_data(system):
    name = unique("purpose")
    assert system.create(name, PURPOSE, weight=0.3).created

    response = system.call(ReadNode, "commander/read", timeout=DEFECT_TIMEOUT, name=name)
    data = yaml.load(response.data, Loader=yaml.FullLoader)
    assert data["name"] == name
    assert data["node_type"] == "RobotPurpose"


@pytest.mark.req("MW-2")
@pytest.mark.xfail(strict=True, reason="Known defect: tareas_pendientes.md §1 #28: commander/save of a cognitive "
                   "node crashes its execution node (yaml.dump of the activation timer)")
def test_saving_a_node_through_the_commander_writes_its_state(system):
    name = unique("purpose")
    assert system.create(name, PURPOSE, weight=0.3).created

    assert system.call(SaveNode, "commander/save", timeout=DEFECT_TIMEOUT, name=name).saved
    saved = system.workdir / f"{name}.yaml"  # saved_data_dir is the working directory of the Commander
    assert yaml.load(saved.read_text(), Loader=yaml.FullLoader)["name"] == name


@pytest.mark.req("MW-2")
@on("five")
def test_a_node_is_loaded_from_a_file_through_the_commander(system, tmp_path):
    name = unique("loaded")
    node_file = tmp_path / f"{name}.yaml"
    node_file.write_text(yaml.safe_dump(
        {"name": name, "class_name": PURPOSE, "node_type": "RobotPurpose", "weight": 0.6}
    ))

    assert system.call(LoadNode, "commander/load", name=name, file=str(node_file)).loaded
    assert system.wait_hosted(name) in system.launched()
    info = system.info(name)
    assert (info.node_name, info.node_type) == (name, "RobotPurpose")
    assert info.current_activation == pytest.approx(0.6)
    assert not system.create(name, PURPOSE).created  # The Commander knows the loaded node
    assert system.delete(name).deleted


@pytest.mark.req("MW-2")
@on("five")
def test_a_complete_configuration_is_loaded_and_nodes_are_added_while_it_runs(system, tmp_path):
    need, drive, cnode = unique("need"), unique("drive"), unique("cnode")
    experiment = write_experiment(tmp_path / "experiment.yaml", [
        {"node_type": "RobotPurpose", "name": need, "class_name": PURPOSE, "parameters": {"weight": 0.5}},
        {"node_type": "Drive", "name": drive, "class_name": DRIVE,
         "parameters": {"neighbors": [{"name": need, "node_type": "RobotPurpose"}]}},
        {"node_type": "CNode", "name": cnode, "class_name": CNODE,
         "parameters": {"neighbors": [{"name": drive, "node_type": "Drive"}]}},
    ])
    activations = system.graph.subscribe(
        Activation, f"cognitive_node/{need}/activation",
        QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT),
    )

    assert system.load_experiment(experiment).loaded
    assert {system.ltm_type(name) for name in (need, drive, cnode)} == {"RobotPurpose", "Drive", "CNode"}
    assert system.ltm_nodes()["CNode"][cnode]["neighbors"] == [{"name": drive, "node_type": "Drive"}]
    system.graph.wait_for(lambda: len(activations) > 0, message=f"the activation of {need}")

    added = unique("added")
    assert system.create(added, PURPOSE).created
    assert system.ltm_type(added) == "RobotPurpose"
    received = len(activations)
    system.graph.wait_for(lambda: len(activations) > received, message=f"{need} still running")
    for name in (added, cnode, drive, need):
        assert system.delete(name).deleted


@pytest.mark.req("MW-2")
@on("five")
@pytest.mark.xfail(strict=True, reason="Known defect: tareas_pendientes.md §1 #30: the Commander registers a node "
                   "whose creation failed, so its name stays taken")
def test_a_failed_creation_does_not_take_the_name(system):
    name = unique("failed")
    assert not system.create(name, "cognitive_nodes.no_such_module.NoSuchClass").created
    assert system.ltm_type(name) is None

    assert system.create(name, PURPOSE).created


@pytest.mark.req("MW-2")
@pytest.mark.xfail(strict=True, reason="Known defect: tareas_pendientes.md §1 #29 (beyond #5): save_config parses "
                   "as YAML the str() of get_data sent by the execution nodes, which fails with any node and "
                   "kills the Commander")
def test_the_complete_configuration_is_saved_through_the_commander(system):
    """A RobotPurpose only: defect #5 (a C-node gives a KeyError) does not apply."""
    name = unique("purpose")
    assert system.create(name, PURPOSE).created

    response = system.call(SaveConfig, "commander/save_config", timeout=DEFECT_TIMEOUT, file="saved")
    assert response.saved
    saved = yaml.load((system.workdir / "saved.yaml").read_text(), Loader=yaml.FullLoader)
    assert name in [node["name"] for node in saved["LTM"]["Nodes"]["RobotPurpose"]]


@pytest.mark.req("MW-2")
@on("five")
@pytest.mark.xfail(strict=True, reason="Known defect: tareas_pendientes.md §1 #7: move_cognitive_node_to "
                   "always answers moved=True")
def test_moving_a_node_that_does_not_exist_fails(system):
    response = system.call(
        MoveCognitiveNodeToExecutionNode, "commander/move_cognitive_node_to", name=unique("missing"),
        ex_id="2",
    )
    assert not response.moved


@pytest.mark.req("MW-2")
@pytest.mark.xfail(strict=True, reason="Known defect: tareas_pendientes.md §1 #6: delete_executor starts "
                   "with raise NotImplementedError")
def test_an_execution_node_is_removed_through_the_commander(system):
    response = system.call(DeleteExecutionNode, "commander/delete_executor", timeout=DEFECT_TIMEOUT, id="1")
    assert response.deleted


# MW-4: "The deployment of the system over the available computational resources does not change the
# cognitive description of an experiment." Implemented part: the mapping of nodes to execution nodes
# (the commander configuration) is independent of the cognitive description (the experiment file).
# SW-5: "The mapping of cognitive nodes to execution nodes is configurable, from all nodes in a single
# execution node to one execution node per cognitive node."


@pytest.mark.req("MW-4", "SW-5")
@on("threaded")
def test_the_same_experiment_gives_the_same_ltm_with_any_commander_configuration(manager, tmp_path):
    need, drive, cnode, other = unique("need"), unique("drive"), unique("cnode"), unique("need")
    names = [need, drive, cnode, other]
    experiment = write_experiment(tmp_path / "experiment.yaml", [
        {"node_type": "RobotPurpose", "name": need, "class_name": PURPOSE, "parameters": {"weight": 0.5}},
        {"node_type": "Drive", "name": drive, "class_name": DRIVE,
         "parameters": {"neighbors": [{"name": need, "node_type": "RobotPurpose"}]}},
        {"node_type": "CNode", "name": cnode, "class_name": CNODE,
         "parameters": {"neighbors": [{"name": drive, "node_type": "Drive"}]}},
        {"node_type": "RobotPurpose", "name": other, "class_name": PURPOSE, "parameters": {"weight": 0.8}},
    ])
    contents, hosts = {}, {}
    for key in ("single", "threaded"):  # One execution node; five execution nodes with two threads
        system = manager.get(key, fresh=True)
        assert system.load_experiment(experiment).loaded
        contents[key] = system.ltm_nodes()
        hosts[key] = {name: system.wait_hosted(name) for name in names}

    assert set(hosts["single"].values()) == {"1"}
    assert len(set(hosts["threaded"].values())) == len(names)
    assert contents["single"] == contents["threaded"]
    assert set(contents["single"]["RobotPurpose"]) == {need, other}
    assert contents["single"]["Drive"][drive]["neighbors"] == [{"name": need, "node_type": "RobotPurpose"}]


# MW-5: "Cognitive processes and nodes request the creation and deletion of nodes from the Commander. The
# execution node that hosts a new node registers it in the LTM." A node requesting the creation of
# another one is checked with the duplication of nodes (SW-3). No cognitive node or process requests
# the deletion of a node from the Commander (none has a client of commander/delete).


@pytest.mark.req("MW-5")
@on("five")
def test_the_hosting_execution_node_registers_a_new_node_before_the_commander_answers(system):
    purpose, cnode = unique("purpose"), unique("cnode")
    neighbors = [{"name": purpose, "node_type": "RobotPurpose"}]
    assert system.create(purpose, PURPOSE).created
    assert system.create(cnode, CNODE, neighbors=neighbors).created

    registry = system.ltm_nodes()  # No wait: the registration is part of the creation
    assert purpose in registry["RobotPurpose"]
    assert registry["CNode"][cnode]["neighbors"] == neighbors
    assert system.wait_hosted(cnode) in system.launched()
    for name in (cnode, purpose):
        assert system.delete(name).deleted


@pytest.mark.req("MW-5")
@on("five")
def test_deleting_a_node_through_the_commander_removes_it_from_the_ltm(system):
    name = unique("purpose")
    assert system.create(name, PURPOSE).created
    assert system.ltm_type(name) == "RobotPurpose"

    assert system.delete(name).deleted
    assert system.ltm_type(name) is None  # No wait: the removal is part of the deletion


@pytest.mark.req("MW-5")
@on("five")
@pytest.mark.xfail(strict=True, reason="Known defect: tareas_pendientes.md §1 #7: a node loaded by an "
                   "execution node (execution_node.load_node) is not registered in the LTM")
def test_the_hosting_execution_node_registers_a_loaded_node(system, tmp_path):
    name = unique("loaded")
    node_file = tmp_path / f"{name}.yaml"
    node_file.write_text(yaml.safe_dump({"name": name, "class_name": PURPOSE, "node_type": "RobotPurpose"}))
    try:
        assert system.call(LoadNode, "commander/load", name=name, file=str(node_file)).loaded
        assert system.ltm_type(name) == "RobotPurpose"
    finally:
        system.delete(name)


# SW-2: "The architecture can be modified while it runs: components can be added, removed or replaced at
# any time, and execution is asynchronous." Implemented part: nodes are created and deleted at run time
# through the Commander while the rest keep running. Replacing a node and reconnecting the nodes that
# depended on a deleted one are not part of the current release.


@pytest.mark.req("SW-2")
@on("five")
def test_nodes_are_added_and_removed_while_the_others_keep_running(system):
    running = unique("running")
    assert system.create(running, PURPOSE, weight=0.9).created
    received = []
    system.graph.client_node.create_subscription(
        Activation, f"cognitive_node/{running}/activation", lambda msg: received.append(time.monotonic()),
        QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT),
    )
    system.graph.wait_for(lambda: len(received) >= 5, message=f"the activation of {running}")

    start = time.monotonic()
    added = [unique("added") for _ in range(3)]
    for name in added:
        assert system.create(name, PURPOSE).created
    for name in added:
        assert system.delete(name).deleted
    end = time.monotonic()
    system.graph.wait_for(lambda: received[-1] > end + 0.2, message=f"{running} still running")

    during = [stamp for stamp in received if start - 1.0 <= stamp <= end + 0.2]
    assert max(np.diff(during)) < 1.0  # The activation kept being published while the others changed
    assert all(system.ltm_type(name) is None for name in added)
    info = system.info(running)
    assert info.current_activation == pytest.approx(0.9)
    assert system.delete(running).deleted


# SW-3: "Knowledge is stored in cognitive nodes, separate from the cognitive processes that operate on
# the LTM, so knowledge elements can be duplicated. A skill may embed the process that executes it."
# Checked: the duplication of knowledge nodes (the duplicate_node service of the cognitive nodes, which
# reserves the name in the LTM and asks the Commander to create the duplicate).


@pytest.mark.req("SW-3", "MW-5")
@on("five")
def test_a_node_duplicates_itself_through_the_commander(system):
    original = unique("cnode")
    neighbors = [{"name": unique("goal"), "node_type": "Goal"}]
    assert system.create(original, CNODE, neighbors=neighbors).created

    first = system.call(DuplicateNode, f"cognitive_node/{original}/duplicate_node", name="",
                        include_neighbors=True)
    second = system.call(DuplicateNode, f"cognitive_node/{original}/duplicate_node", name="",
                         include_neighbors=False)

    assert first.duplicated and second.duplicated
    assert first.duplicate_node_name == f"{original}_dup_0"
    assert second.duplicate_node_name == f"{original}_dup_1"
    cnodes = system.ltm_nodes()["CNode"]
    assert cnodes[original]["neighbors"] == neighbors
    assert cnodes[first.duplicate_node_name]["neighbors"] == neighbors
    assert cnodes[second.duplicate_node_name]["neighbors"] == []
    for duplicate in (first.duplicate_node_name, second.duplicate_node_name):
        assert system.wait_hosted(duplicate) in system.launched()
        assert system.info(duplicate).node_type == "CNode"
        assert not system.create(duplicate, CNODE).created  # Registered in the Commander
    for name in (first.duplicate_node_name, second.duplicate_node_name, original):
        assert system.delete(name).deleted


@pytest.mark.req("SW-3")
@pytest.mark.xfail(strict=True, reason="Known defect: tareas_pendientes.md §1 #32: PNode.duplicate_node uses "
                   "temporary_model, which is only defined for spaces with save_model (UnboundLocalError)")
def test_a_duplicated_pnode_keeps_the_points_of_its_space(system):
    original = unique("pnode")
    assert system.create(original, PNODE, space_class=POINT_SPACE).created
    points = points_container([[0.0, 0.0], [1.0, 1.0], [2.0, 0.5]])
    assert system.call(AddPoints, f"pnode/{original}/add_points", points=points,
                       confidences=[1.0, 1.0, -1.0]).added

    response = system.call(DuplicateNode, f"cognitive_node/{original}/duplicate_node",
                           timeout=DEFECT_TIMEOUT, name="", include_neighbors=True)

    assert response.duplicated
    spaces = [
        Container.from_msg(system.call(SendSpace, f"pnode/{name}/send_space").space).read_numpy()[0]
        for name in (original, response.duplicate_node_name)
    ]
    assert spaces[0].tolist() == spaces[1].tolist()


# SW-5 (see also MW-4): the number of execution nodes is set by the commander configuration, and a node
# can be given an execution node of its own (``new_executor`` in the experiment file), which the
# Commander does not use for other nodes.


@pytest.mark.req("SW-5")
@on("three")
def test_the_number_of_execution_nodes_is_the_one_of_the_configuration(system):
    with open(system.config) as config_file:
        configured = len(yaml.safe_load(config_file)["Commander"]["ExecutionNode"])
    ids = system.configured_execution_nodes()
    assert ids == [str(ex) for ex in range(1, configured + 1)]
    system.graph.wait_for(
        lambda: {f"execution_node_{ex}" for ex in ids} <= system.graph.node_names(),
        message="the execution nodes in the ROS graph",
    )


@pytest.mark.req("SW-5")
@on("five")
def test_a_node_can_get_an_execution_node_of_its_own(system, tmp_path):
    protected = unique("protected")
    experiment = write_experiment(tmp_path / "experiment.yaml", [
        {"node_type": "RobotPurpose", "name": protected, "class_name": PURPOSE, "new_executor": True},
    ])
    before = set(system.launched())

    assert system.load_experiment(experiment).loaded
    new = set(system.launched()) - before
    assert len(new) == 1
    own = new.pop()
    assert system.wait_hosted(protected) == own

    others = [unique("purpose") for _ in range(2 * len(system.configured_execution_nodes()))]
    for name in others:
        assert system.create(name, PURPOSE).created
        assert system.wait_hosted(name) != own
    assert [name for name, ex in system.hosts().items() if ex == own] == [protected]
    for name in others + [protected]:
        assert system.delete(name).deleted


@pytest.mark.req("SW-5")
@on("threaded")
def test_every_node_can_get_an_execution_node_of_its_own(system, tmp_path):
    names = [unique("own") for _ in range(3)]
    experiment = write_experiment(tmp_path / "experiment.yaml", [
        {"node_type": "RobotPurpose", "name": name, "class_name": PURPOSE, "new_executor": True}
        for name in names
    ])
    before = set(system.launched())

    assert system.load_experiment(experiment).loaded
    hosts = {name: system.wait_hosted(name) for name in names}
    assert len(set(hosts.values())) == len(names)
    assert set(hosts.values()) == set(system.launched()) - before
    for name in names:
        assert system.delete(name).deleted
