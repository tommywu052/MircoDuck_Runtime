"""Angular speed about world-up from co-located gyro and gravity directions."""
import torch


def vertical_yaw_rate(imu):
    gyro,gravity=imu[...,:3],imu[...,3:6]
    up=-gravity/gravity.norm(dim=-1,keepdim=True).clamp_min(1e-6)
    return (gyro*up).sum(-1)
