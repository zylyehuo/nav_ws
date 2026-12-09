"""Native rosbag2 metadata and lossless flag insertion for the batch UI."""
from dataclasses import dataclass
from pathlib import Path

import rosbag2_py
from rclpy.serialization import serialize_message
from std_msgs.msg import Bool


@dataclass(frozen=True)
class BagInfo:
    start: float
    end: float
    count: int
    topics: tuple


def open_reader(path):
    path = Path(path).expanduser()
    if path.suffix == '.bag':
        raise ValueError('ROS 1 .bag must first be converted with convert_rosbag1_to_rosbag2.py')
    if not path.exists():
        raise FileNotFoundError(path)
    storage = 'mcap' if path.suffix == '.mcap' else 'sqlite3'
    if path.is_dir():
        import yaml
        metadata = yaml.safe_load((path / 'metadata.yaml').read_text())
        storage = metadata['rosbag2_bagfile_information']['storage_identifier']
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id=storage),
                rosbag2_py.ConverterOptions('', ''))
    return reader


def read_bag_info(path):
    reader = open_reader(path)
    metadata = reader.get_metadata()
    start = metadata.starting_time.nanoseconds / 1e9
    return BagInfo(start, start + metadata.duration.nanoseconds / 1e9,
                   metadata.message_count,
                   tuple(topic.name for topic in reader.get_all_topics_and_types()))


def write_flagged_bag(source, target, event_times, progress):
    """Copy CDR bytes without decoding sensor/custom messages or changing QoS."""
    target = Path(target)
    if target.exists():
        raise FileExistsError(target)
    reader = open_reader(source)
    metadata = reader.get_metadata()
    topics = reader.get_all_topics_and_types()
    flag_topic = '/LIO/set_elevator_flag'
    for topic in topics:
        if topic.name == flag_topic and topic.type != 'std_msgs/msg/Bool':
            raise ValueError(f'{flag_topic} has incompatible type {topic.type}')
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(target), storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('', ''))
    for topic in topics:
        writer.create_topic(topic)
    if flag_topic not in [topic.name for topic in topics]:
        writer.create_topic(rosbag2_py.TopicMetadata(
            name=flag_topic, type='std_msgs/msg/Bool', serialization_format='cdr'))
    times = iter(sorted(round(value * 1e9) for value in event_times))
    pending = next(times, None)
    flag = serialize_message(Bool(data=True))
    processed = 0
    inserted = 0
    while reader.has_next():
        topic, data, stamp = reader.read_next()
        while pending is not None and pending <= stamp:
            writer.write(flag_topic, flag, pending)
            inserted += 1
            pending = next(times, None)
        writer.write(topic, data, stamp)
        processed += 1
        if processed == 1 or processed % 500 == 0:
            progress(processed, metadata.message_count, f'Copied {processed}; flags {inserted}')
    while pending is not None:
        writer.write(flag_topic, flag, pending)
        inserted += 1
        pending = next(times, None)
    del writer  # Finalize metadata before the UI reports success.
    progress(processed, metadata.message_count, f'Finished; flags {inserted}')
