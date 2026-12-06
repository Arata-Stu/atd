"""Normalize diagnostic_msgs values shared by the bridge and bag analysis."""


def diagnostic_level(value):
    # ROS represents the byte field as a one-byte bytes value in Python.
    if isinstance(value, bytes) and len(value) == 1:
        return value[0]
    if type(value) is int and 0 <= value <= 255:
        return value
    return None
