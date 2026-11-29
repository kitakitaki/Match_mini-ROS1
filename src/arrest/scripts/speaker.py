#!/usr/bin/env python
# -*- coding: UTF-8 -*-
"""AI 语音播报模块：把指定文本合成语音并用 mpg123 播放。

用法:
    from speaker import speak
    speak(u'开始导航，请跟紧我')          # 阻塞到播放结束
    speak(u'已到达目标点', wait=False)     # 后台播放，不阻塞调用者
"""
import os
import subprocess
import tempfile
import threading

import rospy

try:
    import ConfigParser
except ImportError:
    import configparser as ConfigParser

PLAYER = 'mpg123'
LANGUAGE = 'zh'
VOICE_OPTIONS = {
    'vol': 5,   # 音量 0-15
    'per': 5,   # 发音人（与 mini4_talk.py 保持一致）
}

_client = None
_client_lock = threading.Lock()
_play_lock = threading.Lock()


def _to_unicode(text):
    if isinstance(text, bytes):
        return text.decode('utf-8')
    return text


def _get_client():
    global _client
    with _client_lock:
        if _client is None:
            config_path = os.environ.get('ARREST_SPEAKER_CONFIG')
            if not config_path:
                package_dir = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
                config_path = os.path.join(package_dir, 'speaker_api.ini')
            config_path = os.path.expanduser(config_path)

            if not os.path.isfile(config_path):
                raise IOError('speaker API config not found: %s '
                              '(copy speaker_api.ini.example to speaker_api.ini)' % config_path)

            config = ConfigParser.ConfigParser()
            if not config.read(config_path):
                raise IOError('cannot read speaker API config: %s' % config_path)

            section = 'baidu_tts'
            try:
                app_id = config.get(section, 'app_id').strip()
                api_key = config.get(section, 'api_key').strip()
                secret_key = config.get(section, 'secret_key').strip()
            except ConfigParser.Error as e:
                raise ValueError('invalid [%s] section in %s: %s'
                                 % (section, config_path, e))
            if not app_id or not api_key or not secret_key:
                raise ValueError('app_id, api_key and secret_key must be set in %s'
                                 % config_path)

            from aip.speech import AipSpeech
            _client = AipSpeech(app_id, api_key, secret_key)
        return _client


def synthesize(text, mp3_path):
    """把 text 合成为 mp3 文件，成功返回 True。"""
    try:
        result = _get_client().synthesis(text, LANGUAGE, 1, VOICE_OPTIONS)
    except Exception as e:
        rospy.logwarn('speaker: TTS request failed: %s', e)
        return False

    # 合成失败时返回的是错误码字典
    if isinstance(result, dict):
        rospy.logwarn('speaker: TTS synthesis failed: %s', result)
        return False

    with open(mp3_path, 'wb') as f:
        f.write(result)
    return True


def play(mp3_path):
    try:
        subprocess.call([PLAYER, '-q', mp3_path])
    except OSError as e:
        rospy.logwarn('speaker: cannot run %s: %s', PLAYER, e)


def speak(text, wait=True):
    """播报 text。wait=True 时阻塞到播放结束，否则在后台线程中播放。"""
    if wait:
        _speak(text)
        return
    worker = threading.Thread(target=_speak, args=(text,))
    worker.daemon = True
    worker.start()


def _speak(text):
    text = _to_unicode(text)
    if not text:
        return
    # 串行播放，避免多段语音叠在一起
    with _play_lock:
        fd, mp3_path = tempfile.mkstemp(prefix='speaker_', suffix='.mp3')
        os.close(fd)
        try:
            if synthesize(text, mp3_path):
                play(mp3_path)
        finally:
            try:
                os.remove(mp3_path)
            except OSError:
                pass


if __name__ == '__main__':
    import sys
    default_text = u'大家好！我是语音播报测试。'
    speak(_to_unicode(sys.argv[1]) if len(sys.argv) > 1 else default_text)
