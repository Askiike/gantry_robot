# -*- coding: utf-8 -*-
"""
@Auth ： 挂科边缘
@File ：detect.py
@IDE ：PyCharm
@Motto:学习新思想，争做新青年
@Email ：179958974@qq.com
"""

from ultralytics import YOLO

if __name__ == '__main__':

    # Load a model
    model = YOLO(model=r'/root/autodl-tmp/ultralytics-8.3.2/runs/train/exp7/weights/best.pt')
    model.predict(source=r'/root/autodl-tmp/ultralytics-8.3.2/test1.jpg',
                  save=True,
                  show=False,
                  )
    model.predict(source=r'/root/autodl-tmp/ultralytics-8.3.2/test2.jpg',
                  save=True,
                  show=False,
                  )
    model.predict(source=r'/root/autodl-tmp/ultralytics-8.3.2/test3.mp4',
                  save=True,
                  show=False,
                  )