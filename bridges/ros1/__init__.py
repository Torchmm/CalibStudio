"""ROS 1 Noetic bag adapter. No ROS library enters the desktop process."""
from rosbags.rosbag1 import Reader
from rosbags.typesys import Stores, get_typestore

def adapter(path):
    store = get_typestore(Stores.ROS1_NOETIC)
    return Reader(path), store, store.deserialize_ros1
