#!/usr/bin/env python
# -*- coding: UTF-8 -*-
"""语音控制节点（reSpeaker 麦克风阵列）。

- 说“开始导航” -> 向 /auto_slam 发布一次 start，触发 auto_slam.py 依次导航
- 说“抓xx”    -> 向 /auto_face 发布目标人名，触发 face_rec.py 找人
- 收到 /get_pos（导航到达） -> 播放提示音
"""
import os
import subprocess
import sys

reload(sys)
sys.setdefaultencoding('utf8')

import rospy

from respeaker_interface import RespeakerInterface
from respeaker_audio import RespeakerAudio
from std_msgs.msg import String

ARRIVE_MP3 = ""


class VoiceController(object):
    def __init__(self, node_name):
        self.node_name = node_name
        rospy.init_node(node_name)
        rospy.on_shutdown(self.shutdown)
        self.respeaker_interface = RespeakerInterface()
        self.respeaker_audio = RespeakerAudio()

    def shutdown(self):
        self.respeaker_interface.close()
        self.respeaker_audio.stop()


def package_dir():
    here = os.path.dirname(os.path.abspath(__file__))
    return os.path.normpath(os.path.join(here, '..'))


def play_arrive_voice():
    """优先播放 voice/zhuabu.mp3，文件缺失时退化为 TTS 播报。"""
    if ARRIVE_MP3 and os.path.isfile(ARRIVE_MP3):
        try:
            subprocess.call(['mpg123', '-q', ARRIVE_MP3])
            return
        except OSError as e:
            rospy.logwarn("voice_controller: cannot run mpg123: %s" % e)
    try:
        from speaker import speak
        speak(u'抓取完成')
    except Exception as e:
        rospy.logwarn("voice_controller: TTS fallback failed: %s" % e)


def callback(msg):
    play_arrive_voice()


if __name__ == '__main__':
    voice_controller = VoiceController("voice_controller")

    ARRIVE_MP3 = rospy.get_param('~arrive_mp3',
                                 os.path.join(package_dir(), 'voice', 'zhuabu.mp3'))
    grab_target = rospy.get_param('~grab_target', 'sunxiaochuan')

    auto_slam = rospy.Publisher('auto_slam', String, queue_size=10)
    auto_face = rospy.Publisher('auto_face', String, queue_size=10)
    rospy.Subscriber("get_pos", String, callback, queue_size=10)
    rate = rospy.Rate(100)

    isPub = False
    while not rospy.is_shutdown():
        text = voice_controller.respeaker_audio.record()
        if text.find("开始导航") >= 0 and isPub is not True:
            auto_slam.publish("start")
            isPub = True
        if text.find("抓") >= 0:
            print("send %s to auto_face" % grab_target)
            auto_face.publish(grab_target)
        direction = voice_controller.respeaker_interface.direction
        print(text)
        print(direction)
        rate.sleep()
