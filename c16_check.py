"""Read-only ROS 2 check for C16 point times and N100 samples."""
import math, statistics, struct, time
from pathlib import Path

def inspect_cloud(m):
    f = {x.name:x for x in m.fields}
    for key,kind in [('time',7),('ring',4)]:
        if key not in f or f[key].datatype != kind:
            raise ValueError('要求 time:float32 和 ring:uint16')
    order = '>' if m.is_bigendian else '<'
    t, r = struct.Struct(order+'f').unpack_from, struct.Struct(order+'H').unpack_from
    times, rings = [], set()
    for row in range(m.height):
        for col in range(m.width):
            pos = row*m.row_step+col*m.point_step
            times.append(t(m.data,pos+f['time'].offset)[0])
            rings.add(r(m.data,pos+f['ring'].offset)[0])
    if not times or not all(map(math.isfinite,times)):
        raise ValueError('空点云或时间非有限')
    return (times[0],min(times),max(times),times[-1],
            sum(b<a for a,b in zip(times,times[1:])),rings)

def main():
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import PointCloud2, Imu
    rclpy.init()
    n=rclpy.create_node('c16_timing_check',enable_rosout=False,start_parameter_services=False)
    scans,imu,errors=[],[],[]
    def stamp(m):
        return m.header.stamp.sec*10**9+m.header.stamp.nanosec
    def cloud(m):
        if len(scans)>=30: return
        delay=(n.get_clock().now().nanoseconds-stamp(m))/1e6
        try: scans.append((stamp(m),delay,*inspect_cloud(m)))
        except (ValueError,struct.error) as e: errors.append(str(e))
    def inertial(m):
        a=m.linear_acceleration
        imu.append((stamp(m),(n.get_clock().now().nanoseconds-stamp(m))/1e6,
                    math.hypot(a.x,a.y,a.z)))
    n.create_subscription(PointCloud2,'/cx/lslidar_point_cloud',cloud,qos_profile_sensor_data)
    n.create_subscription(Imu,'/imu',inertial,qos_profile_sensor_data)
    until=time.monotonic()+10
    try:
        while time.monotonic()<until and (len(scans)<30 or len(imu)<500):
            rclpy.spin_once(n,timeout_sec=.1)
    finally:
        n.destroy_node()
        rclpy.shutdown()
    print('C16 帧数',len(scans),'N100 条数',len(imu),'无效帧',len(errors),errors[:1])
    for name,samples in [('C16',scans),('N100',imu)]:
        if len(samples)>1:
            periods=[(b[0]-a[0])/1e6 for a,b in zip(samples,samples[1:])]
            print(name,'消息周期中位数 %.3f ms，非递增 %d，回调时刻减消息时间中位数 %.3f ms'%(statistics.median(periods),sum(p<=0 for p in periods),statistics.median(x[1] for x in samples)))
    if scans:
        print('ring 合集',sorted(set.union(*(s[-1] for s in scans))))
        print('time 原始值：首点 最小 最大 末点 帧内回退次数')
        for s in scans[:5]: print(' '.join('%.9g'%x for x in s[2:7]))
        print('time 跨度中位数 %.9g，末点非正帧数 %d'%(statistics.median(s[4]-s[3] for s in scans),sum(s[5]<=0 for s in scans)))
    if imu: print('N100 加速度模长中位数 %.4f m/s²'%statistics.median(i[2] for i in imu))
    print('相关源码行（用于判断时间参考点）')
    for ws in ['lslidar_ws','IMU_ws']:
        count=0
        for p in sorted((Path(__file__).resolve().parent/ws/'src').rglob('*')):
            if p.suffix not in ('.cc','.cpp','.hpp','.h') or not p.is_file(): continue
            if not any(k in p.name.lower() for k in ('driver','decoder','ahrs','pointcloud','cx','lidar')):continue
            for i,line in enumerate(p.read_text(errors='replace').splitlines(),1):
                if any(k in line.replace(' ','') for k in ('.time=','->time=','header.stamp=','->header.stamp=','first_point_time=','last_point_time=')):
                    print(p.name,i,line.strip()[:160]);count+=1
                    if count>=22: break
            if count>=22: break
if __name__=='__main__': main()
