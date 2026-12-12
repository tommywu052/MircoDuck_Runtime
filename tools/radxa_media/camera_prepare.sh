#!/bin/sh
# IMX219 sensor mode and ISP crop must agree before AIQ starts.
set -eu
systemctl stop mediad.service rkaiq_3A.service
media-ctl -d /dev/media0 --set-v4l2 '"m00_b_imx219 2-0010":0 [fmt:SRGGB10_1X10/1920x1080]'
media-ctl -d /dev/media0 --set-v4l2 '"rkisp-isp-subdev":0 [fmt:SRGGB10_1X10/1920x1080 crop:(0,0)/1920x1080]'
media-ctl -d /dev/media0 --set-v4l2 '"rkisp-isp-subdev":2 [fmt:YUYV8_2X8/1920x1080 crop:(0,0)/1920x1080]'
systemctl start rkaiq_3A.service
v4l2-ctl -d /dev/video0 --set-fmt-video=width=640,height=360,pixelformat=UYVY
sensor_node=$(media-ctl -d /dev/media0 -e 'm00_b_imx219 2-0010')
v4l2-ctl -d "$sensor_node" --set-ctrl=exposure=600,analogue_gain=512,gain=256
timeout 6 v4l2-ctl -d /dev/video0 --stream-mmap=4 --stream-count=20 --stream-to=/dev/null
