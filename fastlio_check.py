#!/usr/bin/env python3
"""Passive FAST-LIO input inventory. No velocity publishers or service calls."""
import os, platform, shutil, time, statistics
from pathlib import Path

def read(path):
    try:
        return Path(path).read_text().strip('\0\n').splitlines()[0]
    except (OSError, IndexError):
        return '未检测到'

print('板卡',read('/proc/device-tree/model'),platform.machine())
print('系统',read('/etc/os-release'),read('/etc/nv_tegra_release'))
print('ROS',os.getenv('ROS_DISTRO'), 'domain', os.getenv('ROS_DOMAIN_ID','0'))
print('内存',read('/proc/meminfo'),'主目录可用空间',round(shutil.disk_usage(Path.home()).free/2**30,1),'GiB')
root=Path(__file__).resolve().parent
if root.is_dir():
    print('工作空间',sorted(p.name for p in root.iterdir() if p.is_dir()))
try:
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from rosidl_runtime_py.utilities import get_message
    from ament_index_python.packages import get_packages_with_prefixes
except ImportError as e:
    raise SystemExit(f'{e} 请先加载 ROS 2 和传感器工作空间，用 /usr/bin/python3 运行')
print('相关包',sorted(p for p in get_packages_with_prefixes() if any(s in p for s in
    ('livox','velodyne','hesai','rslidar','robosense','lslidar','ouster','fast_lio','fdilink','pandar'))))
rclpy.init()
node=rclpy.create_node('fastlio_input_check',enable_rosout=False,start_parameter_services=False)
streams={}
def watch(name,typ):
    key=(name,typ)
    print(name,typ,flush=True)
    try:
        cls=get_message(typ)
    except Exception as exc:
        print('无法加载消息，请 source 对应驱动的 install/setup.bash',exc)
        return
    stamps=[]
    streams[key]=stamps
    def callback(m):
        s=m.header.stamp
        if not stamps:
            print(name,'frame =',m.header.frame_id,'首帧时间 =',f'{s.sec}.{s.nanosec:09d}')
            if hasattr(m,'fields'):
                print('  点数',m.width*m.height,'字段(名称:类型编号)',[(f.name,f.datatype) for f in m.fields])
            elif hasattr(m,'timebase'):
                print('  timebase',m.timebase,'点数',len(m.points),'点内时间偏移示例',getattr(m.points[-1],'offset_time',None) if m.points else None)
            elif hasattr(m,'ranges'):
                print('  单帧距离数',len(m.ranges),'二维扫描，须另查三维点云来源')
        stamps.append((time.monotonic(),s.sec*10**9+s.nanosec))
    node.create_subscription(cls,name,callback,qos_profile_sensor_data)
def spin(seconds):
    end=time.monotonic()+seconds
    while time.monotonic()<end:
        rclpy.spin_once(node,timeout_sec=.1)
try:
    spin(3)
    print('节点',node.get_node_names())
    for name,types in node.get_topic_names_and_types():
        for typ in types:
            if typ.endswith(('/PointCloud2','/LaserScan','/Imu','/CustomMsg')) and not name.startswith('/rosout'):
                if typ.endswith('/CustomMsg') and 'livox' not in typ: continue
                watch(name,typ)
    if streams: spin(6)
    else: print('未订阅到传感器，请检查驱动、ROS_DOMAIN_ID 和工作空间环境')
    for (name,typ),a in streams.items():
        if len(a)<2:
            print(name,'收到',len(a),'帧，无法估计频率')
            continue
        dt=[(j[1]-i[1])/1e6 for i,j in zip(a,a[1:])]
        print(name,'接收 %.1f Hz，消息时间间隔中位数 %.3f ms，最大 %.3f ms，非递增 %d 次'%(
            (len(a)-1)/(a[-1][0]-a[0][0]),statistics.median(dt),max(dt),sum(x<=0 for x in dt)))
finally:
    node.destroy_node()
    rclpy.shutdown()
