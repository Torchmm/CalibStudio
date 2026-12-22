"""ROS 2 SQLite3 and MCAP including metadata-listed splits."""
from rosbags.rosbag2 import Reader
from rosbags.typesys import Stores, get_typestore

def adapter(path):
    store = get_typestore(Stores.ROS2_HUMBLE)
    return Reader(path), store, store.deserialize_cdr
