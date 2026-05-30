# -*- coding: utf-8 -*-
"""
@Auth ： 挂科边缘
@File ：trian.py
@IDE ：PyCharm
@Motto:学习新思想，争做新青年
@Email ：179958974@qq.com
"""
import warnings
warnings.filterwarnings('ignore')
from ultralytics import YOLO


if __name__ == '__main__':
    #model.load(model=r'F:\YOLO\ultralytics-8.3.2\yolo11n.pt')
    #model = YOLO(model=r'E:\YOLO\ultralytics-8.3.2\yolo11n.pt')
    model = YOLO(model=r'/root/autodl-tmp/ultralytics-8.3.2/ultralytics/cfg/models/11/yolo11.yaml')
    model.train(data=r'data.yaml',
                imgsz=640,
                epochs=100,
                batch=8,
                workers=8,
                device='0',
                optimizer='SGD',
                close_mosaic=10,
                resume=False,

                project='runs/train',
                name='exp',
                single_cls=False,
                cache=False,
                )