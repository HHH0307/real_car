"""Virtual serial bench only. Does not open any physical device."""
import os
import pty
import signal
import struct
import subprocess
import sys
import time
from functools import reduce
from operator import xor
from pathlib import Path

os.environ.update(ROS_LOCALHOST_ONLY='1', ROS_DOMAIN_ID='117')
import rclpy
from geometry_msgs.msg import Twist
from std_srvs.srv import Trigger

os.chdir(Path(__file__).resolve().parent)
master, slave = pty.openpty()
os.set_blocking(master, False)
port = os.ttyname(slave)
assert port.startswith('/dev/pts/')
driver = subprocess.check_output(['ros2', 'pkg', 'prefix', 'turn_on_wheeltec_robot'],text=True).strip()
driver += '/lib/turn_on_wheeltec_robot/wheeltec_robot_node'
proc = subprocess.Popen([sys.executable, '-c',
    "import guard,sys; guard.INPUT='/virtual_wt_bench/input'; guard.run(sys.argv[1],sys.argv[2])",driver,port])
rclpy.init()
node = rclpy.create_node('virtual_wt_bench')
arm = node.create_client(Trigger, '/chassis/arm')
stop = node.create_client(Trigger, '/chassis/stop')
buf = bytearray()
frames = []
feedback = bytearray(22)
feedback[0] = 0x7b
feedback[12:14] = b'\x40\x00'
feedback[20:22] = (24000).to_bytes(2,'big')
feedback.extend([reduce(xor,feedback),0x7d])
now = time.monotonic
next_frame = 0
def pump(duration, pub=None, v=0., feed=True):
    global next_frame
    end = now()+duration
    while now()<end:
        if now()>=next_frame:
            if feed:
                os.write(master,feedback)
            if pub:
                msg=Twist()
                msg.linear.x=v
                pub.publish(msg)
            next_frame=now()+0.05
        rclpy.spin_once(node,timeout_sec=.004)
        try:
            buf.extend(os.read(master,4096))
        except BlockingIOError:
            pass
        while len(buf)>=11:
            if buf[0]==123 and buf[10]==125 and reduce(xor,buf[:10])==0:
                frames.append((now(),struct.unpack('>hhh',buf[3:9])))
                del buf[:11]
            else:
                del buf[0]
def service(client):
    f=client.call_async(Trigger.Request())
    for _ in range(60):
        pump(.02)
        if f.done():
            return f.result().success
    raise RuntimeError('service timeout')
def publisher():
    return node.create_publisher(Twist,'/virtual_wt_bench/input',1)
zero=(0,0,0)
try:
    pump(2)
    assert frames and frames[-1][1]==zero
    p=publisher()
    pump(.5,p,.1)
    assert not any(v!=zero for _,v in frames)
    assert not service(arm)
    node.destroy_publisher(p)
    pump(.8)
    assert service(arm)
    p=publisher()
    pump(.6,p,.1)
    assert frames[-1][1]==(100,0,0)
    t=now()
    pump(.75)
    delay=next(s-t for s,v in frames if s>t and v==zero)
    print('zero frame delay from end of publish loop:',round(delay,3))
    assert delay<.55
    pump(.4,p,.1)
    assert all(v==zero for s,v in frames if s>t+.55)
    for mode in ['stop','limit','odom_loss','duplicate']:
        node.destroy_publisher(p)
        pump(.8)
        assert service(arm)
        p=publisher()
        pump(.5,p,-.1)
        assert frames[-1][1]==(-100,0,0)
        if mode=='stop':
            assert service(stop)
        if mode=='odom_loss':
            pump(.6,p,.1,False)
        if mode=='duplicate':
            other=publisher()
        pump(.45,p,.5 if mode=='limit' else .1)
        if mode=='duplicate':
            node.destroy_publisher(other)
        assert frames[-1][1]==zero,mode
        print(mode,'PASS')
    print('PASS',len(frames),'serial command frames')
finally:
    if proc.poll() is None:
        proc.send_signal(signal.SIGINT)
    pump(1.4)
    proc.wait(timeout=8)
    node.destroy_node()
    rclpy.shutdown()
