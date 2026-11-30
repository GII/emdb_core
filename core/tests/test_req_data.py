"""
Requirement tests of the data representation (specification section 4.4): DATA-1 to DATA-3.

They use the Container classes directly, without ROS nodes. ``to_msg`` needs the real
``core_interfaces`` messages, so these tests run in the ROS 2 workspace.
"""

import numpy as np
import pytest

from core.container import Container, MultiContainer, consolidate_containers


def make_container(labels=("x", "y"), max_size=3, name="sensor", container_type="perception"):
    return Container(name, max_size, container_type, labels=list(labels))


def push_rows(container, rows, timestamps):
    container.push(np.asarray(rows, dtype=np.float64), timestamps=np.asarray(timestamps, dtype=float))


# DATA-1: a single structure, labelled dimensions, timestamp and sample index


@pytest.mark.req("DATA-1")
def test_container_is_a_labelled_array_with_timestamp_and_sample_index():
    container = make_container()
    push_rows(container, [[1.0, 2.0], [3.0, 4.0]], [10.0, 11.0])

    data = container.read()
    assert data.dims == ("sample", "features")
    assert data.coords["features"].values.tolist() == ["x", "y"]
    assert data.coords["timestamp"].values.tolist() == [10.0, 11.0]
    assert data.coords["buffer_index"].values.tolist() == [0, 1]
    assert data.sel(features="y").values.tolist() == [2.0, 4.0]


@pytest.mark.req("DATA-1")
def test_container_has_name_and_type():
    container = make_container(name="arm_position", container_type="perception")
    assert container.name == "arm_position"
    assert container.container_type == "perception"

    container.name = "other"
    assert container.name == "other"


@pytest.mark.req("DATA-1")
@pytest.mark.parametrize(
    "container_type", ["perception", "action", "rewards", "episode", "buffer"]
)
def test_the_same_structure_holds_every_kind_of_information(container_type):
    container = make_container(container_type=container_type)
    push_rows(container, [[1.0, 2.0]], [0.0])
    assert container.container_type == container_type
    assert len(container) == 1


@pytest.mark.req("DATA-1")
def test_push_discards_the_oldest_sample_when_full():
    container = make_container(max_size=3)
    push_rows(container, [[1, 1], [2, 2], [3, 3]], [1, 2, 3])
    push_rows(container, [[4, 4]], [4])

    values, timestamps = container.read_numpy()
    assert len(container) == 3
    assert values[:, 0].tolist() == [2.0, 3.0, 4.0]
    assert timestamps.tolist() == [2.0, 3.0, 4.0]


@pytest.mark.req("DATA-1")
def test_push_of_more_samples_than_capacity_keeps_the_newest():
    container = make_container(max_size=2)
    push_rows(container, [[1, 1], [2, 2], [3, 3]], [1, 2, 3])

    values, _ = container.read_numpy()
    assert values[:, 0].tolist() == [2.0, 3.0]


@pytest.mark.req("DATA-1")
def test_raw_reading_returns_numpy_arrays_in_chronological_order():
    container = make_container(max_size=2)
    push_rows(container, [[1, 10], [2, 20], [3, 30]], [1, 2, 3])

    values, timestamps = container.read_numpy()
    assert isinstance(values, np.ndarray)
    assert isinstance(timestamps, np.ndarray)
    assert values.tolist() == [[2.0, 20.0], [3.0, 30.0]]


@pytest.mark.req("DATA-1")
def test_conversion_to_ros_message_and_back_keeps_contents():
    container = make_container(max_size=4, name="arm", container_type="action")
    container.data.attrs["unit"] = "rad"
    push_rows(container, [[1.5, -2.0], [3.0, 4.25]], [5.0, 6.0])

    msg = container.to_msg()
    assert type(msg).__module__.startswith("core_interfaces.msg")
    assert msg.name == "arm"
    assert msg.container_type == "action"
    assert list(msg.feature_labels) == ["x", "y"]
    assert msg.n_rows == 2

    copy = Container.from_msg(msg)
    values, timestamps = copy.read_numpy()
    assert copy.name == "arm"
    assert copy.container_type == "action"
    assert copy.feature_labels == ["x", "y"]
    assert copy.max_size == 4
    assert copy.data.attrs == {"unit": "rad"}
    assert values.tolist() == [[1.5, -2.0], [3.0, 4.25]]
    assert timestamps.tolist() == [5.0, 6.0]


@pytest.mark.req("DATA-1")
def test_multicontainer_keeps_traces_in_fifo_order():
    traces = MultiContainer("traces", max_traces=2, max_size=3, container_type="buffer", labels=["x"])
    for start in (0, 10, 20):
        trace = Container("trace", 3, "buffer", labels=["x"])
        push_rows(trace, [[start], [start + 1]], [start, start + 1])
        traces.push(trace)

    assert traces.n_traces == 2
    flat = traces.read_flattened()
    assert sorted(flat.sel(features="x").values.tolist()) == [10.0, 11.0, 20.0, 21.0]


# DATA-2: compounding prefixes labels with their source and keeps the oldest timestamp


@pytest.mark.req("DATA-2")
def test_compounded_state_prefixes_labels_with_the_source():
    arm = make_container(labels=["x", "y"], name="arm")
    ball = make_container(labels=["x"], name="ball")
    push_rows(arm, [[1, 2]], [5.0])
    push_rows(ball, [[3]], [7.0])

    state = consolidate_containers([arm, ball], name="state", container_type="perception")

    assert state.feature_labels == ["arm:x", "arm:y", "ball:x"]
    assert state.read_numpy()[0].tolist() == [[1.0, 2.0, 3.0]]


@pytest.mark.req("DATA-2")
def test_compounded_sample_keeps_the_oldest_timestamp():
    arm = make_container(labels=["x"], name="arm")
    ball = make_container(labels=["x"], name="ball")
    push_rows(arm, [[1], [2]], [5.0, 9.0])
    push_rows(ball, [[3], [4]], [7.0, 8.0])

    state = consolidate_containers([arm, ball])

    assert state.read_numpy()[1].tolist() == [5.0, 8.0]


# DATA-3: buffers select the dimensions they keep by their labels


@pytest.mark.req("DATA-3")
def test_push_keeps_only_the_labels_of_the_destination():
    source = make_container(labels=["x", "y", "z"], max_size=2)
    push_rows(source, [[1, 2, 3]], [1.0])
    buffer = make_container(labels=["z", "x"], max_size=2, container_type="buffer")

    buffer.push(source)

    assert buffer.feature_labels == ["z", "x"]
    assert buffer.read_numpy()[0].tolist() == [[3.0, 1.0]]


@pytest.mark.req("DATA-3")
def test_push_of_array_matches_columns_by_label():
    buffer = make_container(labels=["b", "a"], max_size=2, container_type="buffer")
    buffer.push(np.array([[1.0, 2.0, 3.0]]), src_labels=["a", "b", "c"], timestamps=[0.0])

    assert buffer.read_numpy()[0].tolist() == [[2.0, 1.0]]


@pytest.mark.req("DATA-3")
def test_push_rejects_a_source_without_a_selected_label():
    source = make_container(labels=["x"], max_size=1)
    push_rows(source, [[1]], [0.0])
    buffer = make_container(labels=["x", "y"], max_size=1, container_type="buffer")

    with pytest.raises(ValueError):
        buffer.push(source)


@pytest.mark.req("DATA-3")
def test_consolidation_into_a_buffer_keeps_only_its_labels():
    arm = make_container(labels=["x", "y"], name="arm")
    ball = make_container(labels=["x"], name="ball")
    push_rows(arm, [[1, 2]], [1.0])
    push_rows(ball, [[3]], [1.0])
    buffer = make_container(labels=["ball:x", "arm:x"], container_type="buffer")
    push_rows(buffer, [[0, 0]], [0.0])

    result = consolidate_containers([arm, ball], write_container=buffer)

    assert result is buffer
    assert buffer.read_numpy()[0].tolist() == [[0.0, 0.0], [3.0, 1.0]]


@pytest.mark.req("DATA-3")
@pytest.mark.xfail(
    strict=True,
    reason="Known defect: revision_errores_codigo.md, consolidate_containers (proposed PR 5): "
    "'if write_container:' ignores an empty container",
)
def test_consolidation_into_an_empty_buffer_writes_in_it():
    arm = make_container(labels=["x"], name="arm")
    push_rows(arm, [[1]], [1.0])
    buffer = make_container(labels=["arm:x"], container_type="buffer")

    result = consolidate_containers([arm], write_container=buffer)

    assert result is buffer
    assert len(buffer) == 1
