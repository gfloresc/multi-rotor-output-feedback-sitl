"""Helpers to load blf_control ULogs (pyulog) as numpy arrays."""
import numpy as np
from pyulog import ULog


def load(path, topics=None):
    """Return {topic_name[_instance]: {field: array, 't': seconds}} for the requested topics."""
    ulog = ULog(path, topics)
    out = {}
    for d in ulog.data_list:
        name = d.name if d.multi_id == 0 else f'{d.name}_{d.multi_id}'
        data = {k: np.asarray(v) for k, v in d.data.items()}
        data['t'] = data['timestamp'] * 1e-6
        out[name] = data
    out['_params'] = ulog.initial_parameters
    out['_changed_params'] = ulog.changed_parameters
    out['_messages'] = [(m.timestamp * 1e-6, m.message) for m in ulog.logged_messages]
    return out


def vec(d, field, n=3):
    """Stack field[0..n-1] columns into an (N, n) array."""
    return np.column_stack([d[f'{field}[{i}]'] for i in range(n)])


def quat_to_euler(q):
    """(N,4) [w,x,y,z] -> roll, pitch, yaw [rad] (ZYX)."""
    w, x, y, z = q[:, 0], q[:, 1], q[:, 2], q[:, 3]
    roll = np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = np.arcsin(np.clip(2 * (w * y - z * x), -1, 1))
    yaw = np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


def quat_rotate(q, v):
    """Rotate body vectors v (N,3) to the world frame with quaternions q (N,4) [w,x,y,z]."""
    w, x, y, z = q[:, 0:1], q[:, 1:2], q[:, 2:3], q[:, 3:4]
    u = np.hstack([x, y, z])
    t = 2.0 * np.cross(u, v)
    return v + w * t + np.cross(u, t)


# base_link (IMU, centre of mass within 2 mm) is 0.24 m above the Gazebo model frame of the logs recorded
# before the x500_blf_base frame fix (model <pose>0 0 .24</pose>): body FRD offset of base_link
GT_LEVER_OLD = np.array([0.0, 0.0, -0.24])


def gt_base_position(gt, att_gt):
    """Ground-truth NED position of base_link (N,3) at the vehicle_local_position_groundtruth samples.

    gz_bridge publishes the pose of the Gazebo model frame. Logs recorded with the model frame 0.24 m
    below base_link (vehicle at rest: GT z ~ +0.01 m instead of ~ -0.23 m) are corrected with the
    ground-truth attitude: p_base = p_model + R_nb (0, 0, -0.24)."""
    p = np.column_stack([gt['x'], gt['y'], gt['z']])
    if att_gt is None or len(gt['z']) < 20 or np.median(gt['z'][:20]) < -0.1:
        return p
    k = np.clip(np.searchsorted(att_gt['t'], gt['t']), 0, len(att_gt['t']) - 1)
    q = np.column_stack([att_gt[f'q[{i}]'][k] for i in range(4)])
    q /= np.linalg.norm(q, axis=1)[:, None]
    return p + quat_rotate(q, np.tile(GT_LEVER_OLD, (len(q), 1)))
