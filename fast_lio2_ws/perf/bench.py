import os,time,signal,sys,struct,json,subprocess as sp,shutil
from pathlib import Path
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, Imu
from nav_msgs.msg import Odometry
out=Path(os.environ['OUT'])
mode=sys.argv[1] if len(sys.argv)>1 else 'bag'
assert mode in ('bag','live')
rclpy.init()
node=rclpy.create_node('perf_probe')
clock=time.monotonic
streams={}; processes={}; usage=[]
def start(tag,args):
    processes[tag]=sp.Popen(args,stdout=open(out/(tag+'.log'),'w'),stderr=sp.STDOUT,start_new_session=True)
def stop(tag):
    p=processes.get(tag)
    if not p or p.poll()!=None:return
    for sig in (signal.SIGINT,signal.SIGTERM,signal.SIGKILL):
        try:os.killpg(p.pid,sig);p.wait(timeout=5);break
        except sp.TimeoutExpired:pass
        except ProcessLookupError:break
def observe(tag,topic,cls):
    stream=streams[tag]=[]
    def receive(d):
        now=clock()
        sec,ns=struct.unpack_from('<iI',d,4)
        stream.append((now,sec+ns*1e-9,time.time()))
    node.create_subscription(cls,topic,receive,qos_profile_sensor_data,raw=True)
observe('raw','/cx/lslidar_point_cloud',PointCloud2)
observe('adapt','/fastlio/points',PointCloud2)
observe('imu','/imu',Imu)
observe('odom','/Odometry',Odometry)
thermal={p.parent:p.read_text().strip() for p in Path('/sys/class/thermal').glob('thermal_zone*/type')}
hz=os.sysconf('SC_CLK_TCK')
def sample():
    row={'t':clock()}
    for key,p in processes.items():
        try:
            x=Path('/proc/%d/stat'%p.pid).read_text().rsplit(')',1)[1].split()
            row[key]=[(int(x[11])+int(x[12]))/hz,int(x[21])*os.sysconf('SC_PAGE_SIZE')/2**20]
        except OSError:pass
    for path,label in thermal.items():
        if 'cpu' in label.lower() or 'soc' in label.lower():
            try: row[label]=int((path/'temp').read_text())/1000
            except (OSError,ValueError):pass
    usage.append(row)
def spin(seconds):
    t=clock()+seconds
    while clock()<t:
        rclpy.spin_once(node,timeout_sec=.05)
        if not usage or clock()-usage[-1]['t']>=1:sample()
def halt(a,b):raise KeyboardInterrupt
signal.signal(signal.SIGTERM,halt)
try:
    spin(1.5)
    if any(streams.values()) or node.count_publishers('/Odometry'):sys.exit('测试域已有数据，已取消')
    start('mapping',[os.environ['FASTLIO_BIN'],'--ros-args','--params-file',str(out/'config.yaml')])
    start('adapter',['/usr/bin/python3','-u','c16_time_adapter.py'])
    spin(3)
    if any(p.poll()!=None for p in processes.values()):sys.exit('startup failed')
    if mode=='bag':
        start('play',['ros2','bag','play','perf/c16_perf','--rate','1.0','--delay','2','--disable-keyboard-controls','--topics','/imu','/cx/lslidar_point_cloud'])
    else:
        start('lidar',['bash',str(Path(__file__).resolve().parents[2]/'lslidar_ws/start_lslidar.sh')])
        start('imu_driver',['bash',str(Path(__file__).resolve().parents[2]/'IMU_ws/start_imu.sh')])
    starttime=clock()
    while clock()-starttime<(215 if mode=='bag' else 70):
        spin(1)
        if int(clock()-starttime)%10==0:print(round(clock()-starttime),{k:len(v) for k,v in streams.items()},flush=True)
        if mode=='bag' and processes['play'].poll()!=None:break
        if clock()-starttime>18 and not streams['odom']:break
        if processes['mapping'].poll()!=None:break
    if mode=='bag':spin(3)
finally:
    for key in reversed(processes):stop(key)
    node.destroy_node()
    if rclpy.ok():rclpy.shutdown()
    np.savez(out/'timing.npz',**streams)
    (out/'usage.json').write_text(json.dumps(usage))
    print({k:p.returncode for k,p in processes.items()})
if len(streams['odom'])<20:sys.exit('insufficient odometry')
sp.run(['/usr/bin/python3','perf/analyze.py',str(out)],check=True)
