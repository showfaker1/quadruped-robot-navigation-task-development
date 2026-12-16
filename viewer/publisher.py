#!/usr/bin/env python3
"""Publish saved map, cloud and path for visual review; no live hardware."""
from pathlib import Path
from array import array
import os
import struct
import numpy as np
import yaml
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField
from nav_msgs.msg import OccupancyGrid, Path as NavPath
from geometry_msgs.msg import PoseStamped
R = Path('/saved')
folder = R / 'data' / os.environ.get('SAVED_RUN_NAME', 'live_noloop_20261130-173656-330398121')
def pcd():
 raw=(folder/'global.pcd').read_bytes()
 marker=b'DATA binary_compressed\n';idx=raw.index(marker)+len(marker)
 meta=dict(line.split(None,1) for line in raw[:idx].decode('ascii').splitlines() if line and not line.startswith('#'))
 fields=meta['FIELDS'].split();sizes=list(map(int,meta['SIZE'].split()));n=int(meta['POINTS'])
 assert fields==['x','y','z','intensity','timestamp'] and sizes==[4,4,4,4,8] and n>0
 size,expected=struct.unpack_from('<II',raw,idx);buf=memoryview(raw)[idx+8:idx+8+size]
 out=bytearray();i=0
 while i<len(buf):
  c=buf[i];i+=1
  if c<32:
   k=c+1;out.extend(buf[i:i+k]);i+=k
  else:
   k=c>>5;back=((c&31)<<8)+1
   if k==7:k+=buf[i];i+=1
   back+=buf[i];i+=1;start=len(out)-back
   for j in range(k+2):out.append(out[start+j])
 assert len(out)==expected==n*24
 result=np.empty((n,4),dtype='<f4')
 for j in range(4):result[:,j]=np.frombuffer(out,dtype='<f4',count=n,offset=j*n*4)
 return result.tobytes(),n
def pgm():
 raw=(folder/'map.pgm').read_bytes();i=0
 def token():
  nonlocal i
  while i<len(raw):
   if raw[i]==35:
    while i<len(raw) and raw[i]!=10:i+=1
   elif chr(raw[i]).isspace():i+=1
   else:break
  start=i
  while i<len(raw) and not chr(raw[i]).isspace():i+=1
  s=raw[start:i];i+=1
  return s
 assert token()==b'P5';w=int(token());h=int(token());assert int(token())==255
 a=np.frombuffer(raw[i:],dtype=np.uint8);assert len(a)==w*h
 assert set(np.unique(a)).issubset({0,128,255})
 a=np.flipud(a.reshape(h,w));return w,h,np.where(a==128,-1,np.where(a==0,100,0)).astype(np.int8).ravel().tolist()
class Saved(Node):
 def __init__(self):
  super().__init__('saved_wlr_map_review')
  qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
  self.cp=self.create_publisher(PointCloud2,'/saved_review/pointcloud',qos)
  self.mp=self.create_publisher(OccupancyGrid,'/saved_review/map',qos)
  self.pp=self.create_publisher(NavPath,'/saved_review/path',qos)
  cloud,n=pcd();self.c=PointCloud2();self.c.header.frame_id='map';self.c.height=1;self.c.width=n
  self.c.fields=[PointField(name=name,offset=4*i,datatype=PointField.FLOAT32,count=1) for i,name in enumerate(['x','y','z','intensity'])]
  self.c.is_bigendian=False;self.c.point_step=16;self.c.row_step=16*n;self.c.is_dense=True;self.c.data=array('B',cloud)
  config=yaml.safe_load((folder/'map.yaml').read_text());w,h,vals=pgm()
  self.m=OccupancyGrid();self.m.header.frame_id='map';self.m.info.resolution=float(config['resolution'])
  self.m.info.width=w;self.m.info.height=h;self.m.info.origin.position.x=float(config['origin'][0]);self.m.info.origin.position.y=float(config['origin'][1]);self.m.info.origin.orientation.w=1.0;self.m.data=vals
  path_file = R / 'data' / os.environ.get('SAVED_TRACK_NAME', 'path_20261130_094039.txt')
  p = np.loadtxt(path_file, skiprows=1, ndmin=2)
  self.path=NavPath();self.path.header.frame_id='map'
  for _,x,y,z,qx,qy,qz,qw in p:
   ps=PoseStamped();ps.header.frame_id='map';ps.pose.position.x=x;ps.pose.position.y=y;ps.pose.position.z=z
   ps.pose.orientation.x=qx;ps.pose.orientation.y=qy;ps.pose.orientation.z=qz;ps.pose.orientation.w=qw
   self.path.poses.append(ps)
  self.publish_all()
  self.get_logger().info(f'saved cloud {n} points; grid {w}x{h}; path {len(p)} poses')
 def publish_all(self):
  now=self.get_clock().now().to_msg()
  for m in (self.c,self.m,self.path):m.header.stamp=now
  for p in self.path.poses:p.header.stamp=now
  self.cp.publish(self.c);self.mp.publish(self.m);self.pp.publish(self.path)
def main():
 rclpy.init();node=Saved()
 try:rclpy.spin(node)
 finally:node.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
