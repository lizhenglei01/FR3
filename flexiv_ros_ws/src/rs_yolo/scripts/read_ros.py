import rospy
import numpy as np
from sensor_msgs.msg import CameraInfo,Image,PointCloud2
from orbbec_utils import cloud2cloud,numpy2cloud,deproject
import time

class orbbec_on_ros():
    def __init__(self) -> None:
        self.color_intr = None
        self.depth_intr = None
        self.height = None 
        self.width = None
        self.color = None 
        self.depth = None
        self.cloud = None


    def start(self):
        self.get_intr()
        self.sub1 = rospy.Subscriber('/camera/color/image_raw',Image,self.get_color_data)
        self.sub2 = rospy.Subscriber('/camera/depth/image_raw',Image,self.get_depth_data)
        #self.sub3 = rospy.Subscriber('/camera/depth_registered/points',PointCloud2,self.get_cloud_data)
        while True:
            if self.color is not None and self.depth is not None :
                break

    def get_intr(self):
        msg = rospy.wait_for_message('/camera/color/camera_info',CameraInfo)
        self.color_intr = [np.asarray(msg.K).reshape((3,3)),msg.D]
        self.height = msg.height
        self.width = msg.width
        msg = rospy.wait_for_message('/camera/depth/camera_info',CameraInfo)
        self.depth_intr = [np.asarray(msg.K).reshape((3,3)),msg.D]

    def get_aligned_images(self,cloud = False):
        if cloud:
            return self.color_intr, self.depth_intr, self.color, self.depth, self.depth, self.cloud
        return self.color_intr, self.depth_intr, self.color, self.depth, self.depth

    def get_cloud(self,scale = 8):
        points = 0
        for i in range(int(self.height/scale)):
            for j in range(int(self.width/scale)):
                now = i*self.height*scale+j*scale
                points.append([self.cloud[now][2]/1000,-self.cloud[now][0]/1000,-self.cloud[now][1]/1000,self.cloud[now][3],self.cloud[now][4],self.cloud[now][5]])
        msg = cloud2cloud(np.asarray(points))
        return msg
    
    def compute_cloud(self,scale = 8):
        points = []
        colors = []
        c_compressed = self.color[::scale,::scale,:]
        d_compressed = self.depth[::scale,::scale]
        intr = []
        intr.append(np.asarray(self.color_intr[0])/scale)
        for i in range(len(c_compressed)):
            for j in range(len(c_compressed[i])):
                points.append(deproject(intr,[j,i],d_compressed[i][j],reverse = [True,True]))
                colors.append(c_compressed[i][j])
        points = np.asarray(points)/1000
        colors = np.asarray(colors)
        points[:, [0, 1, 2]] = points[:, [2, 0, 1]]
        colors[:, [0, 2]] = colors[:, [2, 0]]
        msg = numpy2cloud(points,colors)
        
        return msg
        
    def stop(self):
        pass

    def get_color_data(self,msg):
        self.color = np.frombuffer(msg.data,np.uint8).reshape((self.height,self.width,3)).copy()
        self.color[:,:, [0, 2]] = self.color[:,:, [2, 0]]

    def get_depth_data(self,msg):
        self.depth = np.frombuffer(msg.data,np.uint16).reshape((self.height,self.width))

    def get_cloud_data(self,msg):
        self.cloud = np.frombuffer(msg.data,np.uint16).reshape((self.height,self.width,6))
    