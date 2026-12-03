import read_orbbec
import cv2
import numpy as np

orbbec = read_orbbec.orbbec_on_python(align_mode = '',rgb=False,depth_profile=[1024,0,15])
orbbec.start()
while True:
    intr,depth,cloud = orbbec.get_depth_image()
    print(cloud.shape)
