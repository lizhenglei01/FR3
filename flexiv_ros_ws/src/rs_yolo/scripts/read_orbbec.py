from pyorbbecsdk import *
from orbbec_utils import frame_to_bgr_image,deproject,cloud2cloud,numpy2cloud
import numpy as np
from sensor_msgs.msg import PointCloud2,PointField

class orbbec_on_python():
    def __init__(self,align_mode='HW',rgb=True,depth_profile = [640,0, 30]) -> None:
        self.pipeline = Pipeline()
        self.device = self.pipeline.get_device()
        self.device_info = self.device.get_device_info()
        self.device_pid = self.device_info.get_pid()
        self.config = Config()
        self.align_mode = align_mode
        self.enable_sync = True
        self.color_intr = None
        self.depth_intr = None
        self.color = None 
        self.depth = None 
        self.cloud = None
        self.scale = None
        #该列表列出了所有的视频流配置,请务必选择其中列出的配置.默认1920*1080@15fps
        profile_list = self.pipeline.get_stream_profile_list(OBSensorType.COLOR_SENSOR)
        self.color_profile = profile_list.get_default_video_stream_profile()

        profile_list = self.pipeline.get_stream_profile_list(OBSensorType.DEPTH_SENSOR)
        self.depth_profile = profile_list.get_video_stream_profile(depth_profile[0], depth_profile[1], OBFormat.Y16, depth_profile[2])
        

        if rgb:
            self.config.enable_stream(self.color_profile)
        self.config.enable_stream(self.depth_profile)
            

        print("color profile : {}x{}@{}_{}".format(self.color_profile.get_width(),
                                                    self.color_profile.get_height(),
                                                    self.color_profile.get_fps(),
                                                    self.color_profile.get_format()))
        print("depth profile : {}x{}@{}_{}".format(self.depth_profile.get_width(),
                                                    self.depth_profile.get_height(),
                                                    self.depth_profile.get_fps(),
                                                    self.depth_profile.get_format()))
        
        self.width = self.color_profile.get_width()
        self.height = self.color_profile.get_height()
        self.depth_width = self.depth_profile.get_width()
        self.depth_height = self.depth_profile.get_height()
        
        
        # 选择对齐方式,HW是硬件对齐,SW是软件对齐
        if self.align_mode == 'HW':
            if self.device_pid == 0x066B:
                # Femto Mega 不支持HW
                self.config.set_align_mode(OBAlignMode.SW_MODE)
            else:
                self.config.set_align_mode(OBAlignMode.HW_MODE)
        elif self.align_mode == 'SW':
            self.config.set_align_mode(OBAlignMode.SW_MODE)
        else:
            self.config.set_align_mode(OBAlignMode.DISABLE)
        if self.enable_sync:
            self.pipeline.enable_frame_sync()

    def start(self):
        self.get_intr()
        self.pipeline.start(self.config)

    def get_intr(self):
        self.color_intr = intrinsics_change(self.color_profile.get_intrinsic(),self.color_profile.get_distortion())
        self.depth_intr = intrinsics_change(self.depth_profile.get_intrinsic(),self.depth_profile.get_distortion())

    def get_aligned_images(self,cloud = False):
        while True:
            frames = self.pipeline.wait_for_frames(100)
            if frames is None:
                continue
            color_frame = frames.get_color_frame()
            if color_frame is None:
                continue
            # covert to RGB format

            self.color = frame_to_bgr_image(color_frame)
            depth_frame = frames.get_depth_frame()
            if depth_frame is None:
                continue

            self.scale = depth_frame.get_depth_scale()
            self.depth = np.frombuffer(depth_frame.get_data(), dtype=np.uint16)
            self.depth = self.depth.reshape((self.height, self.width))
            self.depth = self.depth.astype(np.float32) * self.scale


            # 返回相机内参、深度参数、彩色图、深度图、齐帧中的depth帧
            # orbbec可以直接在硬件上对齐(大概),所以后两个其实是一回事

            # 如果需要点云,则获取点云

            if cloud:
                camera_param = self.pipeline.get_camera_param()
                self.cloud = frames.get_color_point_cloud(camera_param)
                return self.color_intr, self.depth_intr, self.color, self.depth, self.depth, self.cloud
            return self.color_intr, self.depth_intr, self.color, self.depth, self.depth
        
    def get_depth_image(self,cloud=True):
        while True:
            frames = self.pipeline.wait_for_frames(100)
            if frames is None:
                continue
            depth_frame = frames.get_depth_frame()
            if depth_frame is None:
                continue
            self.scale = depth_frame.get_depth_scale()
            self.depth = np.frombuffer(depth_frame.get_data(), dtype=np.uint16)
            self.depth = self.depth.reshape((self.depth_height, self.depth_width))
            self.depth = self.depth.astype(np.float32) * self.scale
            if cloud:
                self.cloud = frames.get_point_cloud(self.pipeline.get_camera_param())
            return self.depth_intr,self.depth,self.cloud
    
    def get_cloud(self,scale = 8):
        points = []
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
        self.pipeline.stop()


def intrinsics_change(orbbec_intrinsics,orbbec_distortion):
    intr = np.asarray([[orbbec_intrinsics.fx,0,orbbec_intrinsics.cx],[0,orbbec_intrinsics.fy,orbbec_intrinsics.cy],[0,0,1]])
    coeff = np.asarray([orbbec_distortion.k1,orbbec_distortion.k2,orbbec_distortion.p1,orbbec_distortion.p2,orbbec_distortion.k3,orbbec_distortion.k4,orbbec_distortion.k5,orbbec_distortion.k6])
    return [intr,coeff]



