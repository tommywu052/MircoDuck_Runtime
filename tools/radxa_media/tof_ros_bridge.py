"""Existing PC ToF stream -> ROS2 PointCloud2; never open the board's I2C bus.

WSL NAT: run --relay with Windows Python, pipe its JSON lines to --stdin in ROS2.
The relay renews only the existing depth-view lease. It never wakes RGB or motion.
"""
import argparse
import json
import queue
import struct
import sys
import threading
import time
import urllib.request
import subprocess
import shlex
from pathlib import Path
import base64
from array import array
import math
from tof_geometry import point_cloud


def relay(url, output=sys.stdout, fusion=False):
    headers = {'Origin': url, 'X-Duck-Camera': '1'}
    def control(action):
        req = urllib.request.Request(url + ('/native/rgbd/' if fusion else '/native/tof/') + action, data=b'', headers=headers)
        with urllib.request.urlopen(req, timeout=5) as response:
            return json.load(response)
    active = False
    while True:
        before = time.monotonic()
        try:
            status = control('poll' if active else 'start')
            active = status.get('running', False)
            cloud = status if fusion else point_cloud(status)
        except Exception as exc:
            active = False
            cloud = {'fresh': False, 'points': [], 'message': type(exc).__name__}
        try:
            print(json.dumps(cloud), file=output, flush=True)
        except (BrokenPipeError, OSError):
            return
        time.sleep(max(0, .2 - (time.monotonic() - before)))


def packed_xyz(points):
    return b''.join(struct.pack('<fff', p['x'], p['y'], p['z']) for p in points)


def packed_xyzrgb(points):
    return b''.join(struct.pack('<fffI',p['x'],p['y'],p['z'],(p['r']<<16)|(p['g']<<8)|p['b']) for p in points)


def sparse_depth(points,width,height):
    depths = array('f',[float('nan')])*(width*height)
    for point in points:
        u,v,z = point['u'],point['v'],point['z']
        if not (0 <= u < width and 0 <= v < height and math.isfinite(z) and z > 0):
            continue
        index = v*width+u
        if not math.isfinite(depths[index]) or z < depths[index]:
            depths[index] = z
    if sys.byteorder != 'little':
        depths.byteswap()
    return depths.tobytes()


def consume(flip_x=False, flip_y=False, fusion=False):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import PointCloud2, PointField, Image, CameraInfo
    from std_msgs.msg import String
    messages = queue.Queue(maxsize=1)
    finished = threading.Event()
    def read():
        for line in sys.stdin:
            try:
                value = json.loads(line)
                if messages.full():
                    messages.get_nowait()
                messages.put_nowait((time.monotonic(), value))
            except (ValueError, queue.Empty):
                pass
        finished.set()
    threading.Thread(target=read, daemon=True).start()
    rclpy.init()
    node = Node('duck_rgbd_fusion' if fusion else 'duck_tof_pointcloud')
    topic = '/duck/rgbd/points' if fusion else '/duck/tof/points'
    pub = node.create_publisher(PointCloud2, topic, qos_profile_sensor_data)
    if fusion:
        image_pub = node.create_publisher(Image,'/duck/rgbd/image_raw',qos_profile_sensor_data)
        overlay_pub = node.create_publisher(Image,'/duck/rgbd/overlay',qos_profile_sensor_data)
        depth_pub = node.create_publisher(Image,'/duck/rgbd/depth_sparse',qos_profile_sensor_data)
        info_pub = node.create_publisher(CameraInfo,'/duck/rgbd/camera_info',qos_profile_sensor_data)
        meta_pub = node.create_publisher(String,'/duck/rgbd/alignment_status',qos_profile_sensor_data)
        import cv2
        import numpy as np
    last_seq = None
    latest = None
    cleared = False
    last_viewer = time.monotonic()
    def publish():
        nonlocal last_seq, latest, cleared, last_viewer
        if pub.get_subscription_count():
            last_viewer = time.monotonic()
        elif time.monotonic() - last_viewer > 20:
            node.get_logger().info('No point-cloud viewers for 20 seconds; stopping bridge')
            rclpy.shutdown()
            return
        if finished.is_set() and messages.empty():
            rclpy.shutdown()
            return
        try:
            latest = messages.get_nowait()
        except queue.Empty:
            pass
        at, cloud = latest if latest else (0, {})
        fresh = time.monotonic()-at < 1.5 and cloud.get('fresh', False)
        image_live = fusion and time.monotonic()-at < 1.5 and cloud.get('rgb_jpeg_b64')
        if (fresh or image_live) and last_seq == cloud.get('seq') and not cleared:
            return
        if not fresh and not image_live and cleared:
            return
        points = [dict(p, x=p['x']*(-1 if flip_x else 1), y=p['y']*(-1 if flip_y else 1))
                  for p in cloud.get('points', [])] if fresh else []
        message = PointCloud2()
        message.header.frame_id = 'camera_optical_frame' if fusion else 'tof_optical_frame'
        # PC receipt time, not a synchronized camera exposure timestamp.
        message.header.stamp = node.get_clock().now().to_msg()
        message.height, message.width = 1, len(points)
        message.fields = [PointField(name=name, offset=i*4, datatype=PointField.FLOAT32, count=1)
                          for i, name in enumerate(('x', 'y', 'z'))]
        if fusion:
            message.fields.append(PointField(name='rgb',offset=12,datatype=PointField.UINT32,count=1))
        message.is_bigendian, message.is_dense = False, True
        message.point_step = 16 if fusion else 12
        message.row_step = message.point_step*len(points)
        message.data = packed_xyzrgb(points) if fusion else packed_xyz(points)
        pub.publish(message)
        if fusion:
            width,height = int(cloud.get('width',360)),int(cloud.get('height',640))
            def publish_image(publisher,pixels,encoding,step):
                value = Image()
                value.header = message.header
                value.width,value.height = width,height
                value.encoding,value.step,value.is_bigendian = encoding,step,False
                value.data = pixels
                publisher.publish(value)
            for key,publisher in (('rgb_jpeg_b64',image_pub),('overlay_jpeg_b64',overlay_pub)):
                pixels = None
                if image_live and cloud.get(key):
                    pixels = cv2.imdecode(np.frombuffer(base64.b64decode(cloud[key]),np.uint8),cv2.IMREAD_COLOR)
                if pixels is None or pixels.shape[:2] != (height,width):
                    pixels = np.zeros((height,width,3),np.uint8)
                publish_image(publisher,pixels.tobytes(),'bgr8',width*3)
            publish_image(depth_pub,sparse_depth(points,width,height),'32FC1',width*4)
            info = CameraInfo()
            info.header = message.header
            info.width,info.height = width,height
            # Per ROS convention K[0]==0 signals uncalibrated camera intrinsics.
            if fresh and cloud.get('intrinsics_supplied') and len(cloud.get('distortion',[])) in (4,5,8):
                info.k = [float(x) for row in cloud['camera_matrix'] for x in row]
                info.d = cloud['distortion']
                info.distortion_model = 'rational_polynomial' if len(info.d)==8 else 'plumb_bob'
                info.r = [1.,0.,0.,0.,1.,0.,0.,0.,1.]
                k = info.k
                info.p = [k[0],k[1],k[2],0.,k[3],k[4],k[5],0.,k[6],k[7],k[8],0.]
            info_pub.publish(info)
            meta = String()
            meta.data = json.dumps({'fresh':fresh,'calibration':cloud.get('calibration_state','unavailable'),
                                   'skew_ms':cloud.get('skew_ms'),'timing':cloud.get('timing'),
                                   'near_field':cloud.get('near_field'),
                                   'sparse_points':len(points),'message':cloud.get('message','')})
            meta_pub.publish(meta)
        if last_seq is None and fresh:
            node.get_logger().info('Live ToF point cloud: '+topic)
        last_seq, cleared = cloud.get('seq'), not fresh
    node.create_timer(.1, publish)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--relay', action='store_true')
    parser.add_argument('--stdin', action='store_true')
    parser.add_argument('--wsl', action='store_true', help='Windows: start Humble consumer in WSL')
    parser.add_argument('--fusion', action='store_true', help='On-demand RGB + ToF sparse fusion')
    parser.add_argument('--url', default='http://127.0.0.1:19542')
    parser.add_argument('--flip-x', action='store_true')
    parser.add_argument('--flip-y', action='store_true')
    args = parser.parse_args()
    if args.wsl:
        path = Path(__file__).resolve().as_posix()
        linux_path = '/mnt/' + path[0].lower() + path[2:]
        command = ('source /opt/ros/humble/setup.bash; export ROS_DOMAIN_ID=42 ROS_LOCALHOST_ONLY=1; '
                   'exec python3 -u ' + shlex.quote(linux_path) + ' --stdin')
        if args.flip_x:
            command += ' --flip-x'
        if args.flip_y:
            command += ' --flip-y'
        if args.fusion:
            command += ' --fusion'
        process = subprocess.Popen(['wsl.exe', '-d', 'Ubuntu-22.04', '--', 'bash', '-lc', command],
                                   stdin=subprocess.PIPE, text=True, encoding='utf-8')
        try:
            relay(args.url.rstrip('/'), process.stdin, fusion=args.fusion)
        finally:
            process.stdin.close()
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.terminate()
    elif args.relay:
        relay(args.url.rstrip('/'), fusion=args.fusion)
    elif args.stdin:
        consume(args.flip_x, args.flip_y, fusion=args.fusion)
    else:
        parser.error('Choose --relay or --stdin')
