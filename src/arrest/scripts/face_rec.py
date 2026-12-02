#!/usr/bin/env python
# -*- coding: UTF-8 -*-
"""LBPH 人脸识别 + 目标人物视觉伺服。

订阅 /auto_face：收到人名后打开摄像头，先用 LBPH 判断画面里有没有这个人；
确认是本人才跟随：人脸偏左 / 偏右时原地转向，太远前进、太近后退，
目标丢失时立即停车。跟随控制律沿用已经实测验证过的版本。

训练集目录结构（每个子目录是一个人，目录名即类别名）：
    data/kobe/0001.jpg ...
    data/sunxiaochuan/0001.jpg ...
"""

from __future__ import print_function

import os
import sys
import threading
import time

import cv2
import numpy as np
import rospy
from geometry_msgs.msg import Twist
from std_msgs.msg import String

WINDOW = 'face_detector'
CASCADE_NAME = 'haarcascade_frontalface_default.xml'

CFG = {}
NAMES = []
MODEL = None
FACE_CASCADE = None
PUB = None
CONFIDENCE_THRESHOLD = 50.0
LAST_FINISH = 0.0
REARM_DELAY = 5.0
FOLLOW_LOCK = threading.Lock()


def script_dir():
    return os.path.dirname(os.path.abspath(__file__))


def package_dir():
    return os.path.normpath(os.path.join(script_dir(), '..'))


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def get_bool(name, default):
    """launch / 命令行传进来的 false 可能是字符串，不能直接 bool()。"""
    v = rospy.get_param(name, default)
    if isinstance(v, bool):
        return v
    return str(v).strip().lower() in ('1', 'true', 'yes', 'on')


def find_cascade(explicit):
    """按优先级找 Haar 人脸模型：用户指定 -> 包内 cascades -> OpenCV 自带。"""
    candidates = []
    if explicit:
        candidates.append(explicit)
    candidates.extend([
        os.path.join(script_dir(), 'cascades', CASCADE_NAME),
        os.path.join(package_dir(), 'scripts', 'cascades', CASCADE_NAME),
    ])
    try:
        candidates.append(os.path.join(cv2.data.haarcascades, CASCADE_NAME))
    except Exception:
        pass
    candidates.extend([
        '/usr/share/opencv/haarcascades/' + CASCADE_NAME,
        '/usr/share/opencv4/haarcascades/' + CASCADE_NAME,
        '/usr/local/share/OpenCV/haarcascades/' + CASCADE_NAME,
        '/usr/share/OpenCV/haarcascades/' + CASCADE_NAME,
    ])
    for path in candidates:
        if path and os.path.isfile(path):
            return path
    return None


def read_images(path):
    """读取训练集；没有图片的子目录会被跳过，保证 names 下标与标签一致。"""
    names, X, y = [], [], []
    for dirname, dirnames, filenames in os.walk(path):
        for subdirname in sorted(dirnames):
            subject_path = os.path.join(dirname, subdirname)
            samples = []
            for filename in sorted(os.listdir(subject_path)):
                if filename == '.directory':
                    continue
                filepath = os.path.join(subject_path, filename)
                im = cv2.imread(filepath, cv2.IMREAD_GRAYSCALE)
                if im is None:
                    print('image ' + filepath + ' is None')
                    continue
                samples.append(np.asarray(im, dtype=np.uint8))
            if not samples:
                continue
            label = len(names)
            names.append(subdirname)
            X.extend(samples)
            y.extend([label] * len(samples))
    return names, X, y


def build_cfg():
    return {
        'camera': int(rospy.get_param('~camera', rospy.get_param('~camera_index', 0))),
        'width': int(rospy.get_param('~width', 640)),
        'height': int(rospy.get_param('~height', 480)),
        'rate': float(rospy.get_param('~rate', 20.0)),
        'cmd_topic': str(rospy.get_param('~cmd_topic', '/cmd_vel')),
        'max_linear': float(rospy.get_param('~max_linear', 0.10)),
        'max_angular': float(rospy.get_param('~max_angular', 0.40)),
        'reverse_speed': float(rospy.get_param('~reverse_speed', 0.06)),
        'far_ratio': float(rospy.get_param('~far_ratio', 0.12)),
        'near_ratio': float(rospy.get_param('~near_ratio', 0.34)),
        'dead_zone': float(rospy.get_param('~dead_zone', 0.06)),
        'angular_gain': float(rospy.get_param('~angular_gain', 1.8)),
        # 偏移变化率的阻尼系数；设为 0 可退回原来的比例控制
        'angular_kd': max(0.0, float(rospy.get_param('~angular_kd', 0.03))),
        'derivative_tau': max(0.0, float(rospy.get_param('~derivative_tau', 0.15))),
        'turn_only_err': float(rospy.get_param('~turn_only_err', 0.55)),
        'min_face': int(rospy.get_param('~min_face', 20)),
        # False 时跳过身份校验，直接跟随画面中最大的人脸（调试用）
        'require_identity': get_bool('~require_identity', True),
        'invert_linear': get_bool('~invert_linear', False),
        'invert_angular': get_bool('~invert_angular', False),
        'start_delay': float(rospy.get_param('~start_delay', 3.0)),
        'lost_timeout': float(rospy.get_param('~lost_timeout', 0.0)),
        'max_runtime': float(rospy.get_param('~max_runtime', 300.0)),
        'show_window': get_bool('~show_window', True),
        'flip': get_bool('~flip', False),
    }


class AngularPD(object):
    """按画面水平偏差计算角速度；滤波微分抑制转向过冲。"""

    def __init__(self, cfg):
        self.cfg = cfg
        self.reset()

    def reset(self):
        self.last_err = None
        self.last_time = None
        self.derivative = 0.0

    def update(self, err, now):
        cfg = self.cfg
        # 死区内清空历史，重新离开死区时不产生微分冲击。
        if abs(err) <= cfg['dead_zone']:
            self.reset()
            return 0.0

        derivative = 0.0
        if self.last_time is not None:
            dt = now - self.last_time
            # 时间倒退、重复或间隔过长时重新开始，不计算微分。
            if 0.001 <= dt <= 0.5:
                raw = (err - self.last_err) / dt
                alpha = dt / (cfg['derivative_tau'] + dt)
                derivative = self.derivative + alpha * (raw - self.derivative)
        self.last_time = now
        self.last_err = err
        self.derivative = derivative

        # 与原 angular_gain 的比例含义保持一致，微分项使用 rad/s。
        angular = -(cfg['max_angular'] * cfg['angular_gain'] * err
                    + cfg['angular_kd'] * derivative)
        return clamp(angular, -cfg['max_angular'], cfg['max_angular'])


def control_law(area_ratio, err, cfg, angular_controller, now):
    """面积比例控制前后距离，水平偏差使用带滤波微分的 PD。"""
    if abs(err) > cfg['turn_only_err']:
        linear = 0.0
    elif area_ratio > cfg['near_ratio']:
        over = clamp((area_ratio - cfg['near_ratio']) / 0.20, 0.0, 1.0)
        linear = -cfg['reverse_speed'] * over
    elif area_ratio < cfg['far_ratio']:
        under = clamp((cfg['far_ratio'] - area_ratio) / cfg['far_ratio'], 0.0, 1.0)
        linear = cfg['max_linear'] * under
    else:
        linear = 0.0

    return linear, angular_controller.update(err, now)


def open_camera(index, width, height, fps):
    cap = cv2.VideoCapture(index)
    if not cap.isOpened():
        cap.release()
        # 有些 OpenCV 版本要显式指定 V4L2 后端
        try:
            cap = cv2.VideoCapture(index, cv2.CAP_V4L2)
        except Exception:
            cap = cv2.VideoCapture(index)
    if not cap.isOpened():
        return None

    try:
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        cap.set(cv2.CAP_PROP_FPS, fps)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    except Exception:
        pass
    return cap


def camera_hint(index):
    print('  排查建议：')
    print('    1) 摄像头是否被 usb_cam 等程序占用：fuser -v /dev/video%d' % index)
    print('    2) 摄像头序号是否正确：v4l2-ctl --list-devices ; ls -l /dev/video*')
    print('    3) 当前用户是否在 video 组：groups')
    print('    4) 换一个序号试试：rosrun arrest face_rec.py _camera:=1')


def publish_stop():
    if PUB is None:
        return
    try:
        PUB.publish(Twist())
    except Exception:
        pass


def draw_status(view, text, color, cfg):
    cv2.putText(view, text, (8, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 2)
    fw = view.shape[1]
    dz = int(cfg['dead_zone'] * fw / 2.0)
    if dz > 0:
        cv2.line(view, (fw // 2 - dz, 0), (fw // 2 - dz, view.shape[0]), (110, 110, 110), 1)
        cv2.line(view, (fw // 2 + dz, 0), (fw // 2 + dz, view.shape[0]), (110, 110, 110), 1)


def follow(target_name):
    """打开摄像头，只跟随识别为 target_name 的本人；返回后停止底盘。"""
    cfg = CFG
    names = NAMES
    model = MODEL
    face_cascade = FACE_CASCADE

    if cfg['require_identity'] and target_name not in names:
        rospy.logwarn('face_rec: target "%s" not in dataset classes %s, '
                      'will never follow. Check ~grab_target / ~aliases.' % (target_name, names))

    show = cfg['show_window']
    if show and sys.platform.startswith('linux') and not os.environ.get('DISPLAY'):
        print('提示：没有 DISPLAY，自动使用无窗口模式')
        show = False

    cap = open_camera(cfg['camera'], cfg['width'], cfg['height'], cfg['rate'])
    if cap is None:
        rospy.logerr('face_rec: cannot open camera index=%d (/dev/video%d)'
                     % (cfg['camera'], cfg['camera']))
        camera_hint(cfg['camera'])
        return

    ok = False
    frame = None
    for _ in range(15):
        ok, frame = cap.read()
        if ok and frame is not None:
            break
        time.sleep(0.05)
    if not ok or frame is None:
        rospy.logerr('face_rec: camera opened but no frames received')
        camera_hint(cfg['camera'])
        cap.release()
        return

    real_h, real_w = frame.shape[0:2]
    rospy.loginfo('face_rec: camera index=%d, %dx%d; following "%s"; '
                  'cmd=%s max_linear=%.2f max_angular=%.2f'
                  % (cfg['camera'], real_w, real_h, target_name,
                     cfg['cmd_topic'], cfg['max_linear'], cfg['max_angular']))

    if show:
        try:
            cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL)
            try:
                cv2.resizeWindow(WINDOW, 640, 480)
            except Exception:
                pass
        except Exception as exc:
            print('提示：创建窗口失败（%s），改为无窗口模式' % exc)
            show = False

    rate = rospy.Rate(max(1.0, cfg['rate']))
    start_time = time.time()
    last_seen = start_time
    last_print = 0.0
    fps_ema = 0.0
    sm_v = 0.0
    sm_w = 0.0
    angular_controller = AngularPD(cfg)
    # Python 2 on ROS Melodic has no time.monotonic.
    control_clock = getattr(time, "monotonic", time.time)
    paused = False
    fail_count = 0
    window_visible = False

    print('倒计时 %.1f 秒后开始跟随；倒计时期间车不会动。'
          % max(0.0, cfg['start_delay']))

    try:
        while not rospy.is_shutdown():
            loop_t0 = time.time()
            ok, frame = cap.read()
            if not ok or frame is None:
                # 读帧失败时立即停车，避免沿用上一帧的速度。
                publish_stop()
                sm_v, sm_w = 0.0, 0.0
                angular_controller.reset()
                fail_count += 1
                if fail_count >= 30:
                    rospy.logerr('face_rec: no frame for 30 consecutive reads, stop')
                    break
                time.sleep(0.02)
                continue
            fail_count = 0

            if cfg['flip']:
                frame = cv2.flip(frame, -1)

            fh, fw = frame.shape[0:2]
            small = cv2.resize(frame, (max(1, fw // 2), max(1, fh // 2)))
            sh, sw_img = small.shape[0:2]
            gray = cv2.cvtColor(small, cv2.COLOR_BGR2GRAY)

            # 半分辨率检测，速度快一倍；面积和偏移都是相对量，不受影响
            faces = face_cascade.detectMultiScale(
                gray, 1.2, 5, 0, (cfg['min_face'], cfg['min_face']))

            now = time.time()
            remain = cfg['start_delay'] - (now - start_time)
            starting = remain > 0.0

            detections = []
            for (fx, fy, fw_box, fh_box) in faces:
                name = None
                confidence = None
                roi = gray[fy:fy + fh_box, fx:fx + fw_box]
                if roi.size:
                    try:
                        roi = cv2.resize(roi, (200, 200),
                                         interpolation=cv2.INTER_LINEAR)
                        p_label, p_confidence = model.predict(roi)
                        name = names[p_label]
                        confidence = float(p_confidence)
                    except Exception:
                        name = None
                detections.append((fx, fy, fw_box, fh_box, name, confidence))

            if cfg['require_identity']:
                matches = [d for d in detections
                           if d[4] == target_name and d[5] is not None
                           and d[5] < CONFIDENCE_THRESHOLD]
            else:
                matches = list(detections)

            target = None
            area_ratio = 0.0
            err = 0.0
            if matches:
                # 多张符合的脸时取面积最大的（离得最近的那张）
                target = max(matches, key=lambda d: d[2] * d[3])
                fx, fy, fw_box, fh_box = target[0:4]
                area_ratio = float(fw_box * fh_box) / float(sw_img * sh)
                center_x = fx + fw_box / 2.0
                err = (center_x - sw_img / 2.0) / (sw_img / 2.0)
                last_seen = now

            if target is not None and not starting and not paused:
                target_v, target_w = control_law(
                    area_ratio, err, cfg, angular_controller, control_clock())
                sm_v = 0.35 * target_v + 0.65 * sm_v
                sm_w = 0.35 * target_w + 0.65 * sm_w
            else:
                sm_v, sm_w = 0.0, 0.0
                angular_controller.reset()

            sm_v = clamp(sm_v, -cfg['reverse_speed'], cfg['max_linear'])
            sm_w = clamp(sm_w, -cfg['max_angular'], cfg['max_angular'])
            if cfg['invert_linear']:
                sm_v = -sm_v
            if cfg['invert_angular']:
                sm_w = -sm_w

            cmd = Twist()
            cmd.linear.x = sm_v
            cmd.angular.z = sm_w
            PUB.publish(cmd)

            # ---------- 画界面 ----------
            view = frame
            sx = float(fw) / float(sw_img)
            sy = float(fh) / float(sh)
            for (bx, by, bw, bh, name, confidence) in detections:
                color = (0, 255, 0)
                if target is not None and (bx, by, bw, bh) == target[0:4]:
                    color = (255, 160, 0)
                cv2.rectangle(view,
                              (int(bx * sx), int(by * sy)),
                              (int((bx + bw) * sx), int((by + bh) * sy)),
                              color, 2)
                if name is not None:
                    label = '%s %.0f' % (name, confidence)
                    cv2.putText(view, label, (int(bx * sx), int(by * sy) - 8),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)

            cv2.line(view, (fw // 2, 0), (fw // 2, fh), (0, 200, 255), 1)

            if paused:
                status = 'PAUSED  (space to resume)'
                color = (0, 165, 255)
            elif starting:
                status = 'STARTING in %.1fs' % max(0.0, remain)
                color = (0, 255, 255)
            elif target is not None:
                status = 'FOLLOW %s area=%.2f err=%+.2f v=%.2f w=%.2f' % (
                    target_name, area_ratio, err, sm_v, sm_w)
                color = (0, 255, 0)
            else:
                status = 'NO TARGET %.1fs - stopped' % (now - last_seen)
                color = (0, 0, 255)
            draw_status(view, status, color, cfg)
            cv2.putText(view, 'FPS %d   q=quit   space=pause' % int(fps_ema),
                        (8, 52), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 0), 1)

            if show:
                try:
                    cv2.imshow(WINDOW, view)
                    key = cv2.waitKey(1) & 0xFF
                    if key in (ord('q'), 27):
                        break
                    if key == ord(' '):
                        paused = not paused
                        if paused:
                            publish_stop()
                    try:
                        prop = cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE)
                    except Exception:
                        prop = 1
                    if prop >= 1:
                        window_visible = True
                    elif window_visible:
                        # 只有窗口曾经显示过，才把“不可见”当成用户关窗口
                        break
                except Exception as exc:
                    print('窗口异常（%s），切换为无窗口模式' % exc)
                    show = False

            # ---------- 状态打印 ----------
            if now - last_print >= 1.0:
                last_print = now
                if starting:
                    print('[face_rec] starting in %.1f s ...' % max(0.0, remain))
                elif paused:
                    print('[face_rec] PAUSED')
                elif target is not None:
                    print('[face_rec] FOLLOW %s area=%.2f err=%+.2f v=%.2f w=%.2f fps=%d'
                          % (target_name, area_ratio, err, sm_v, sm_w, int(fps_ema)))
                else:
                    print('[face_rec] NO TARGET %.1fs  stop' % (now - last_seen))

            if cfg['lost_timeout'] > 0 and target is None:
                if now - last_seen >= cfg['lost_timeout']:
                    print('人脸丢失超过 %.1f 秒，自动退出跟随' % cfg['lost_timeout'])
                    break

            if cfg['max_runtime'] > 0 and now - start_time >= cfg['max_runtime']:
                print('到达最长运行时间 %.0f 秒，自动退出跟随' % cfg['max_runtime'])
                break

            dt = time.time() - loop_t0
            if dt > 1e-6:
                inst = 1.0 / dt
                fps_ema = inst if fps_ema <= 0 else (0.9 * fps_ema + 0.1 * inst)

            rate.sleep()

    except rospy.ROSInterruptException:
        print('\nROS 正在关闭，准备退出')
    except KeyboardInterrupt:
        print('\n收到 Ctrl-C，准备退出')
    finally:
        # 退出前连发几次 0 速度，确保底盘收到“停”
        for _ in range(3):
            publish_stop()
            time.sleep(0.05)
        cap.release()
        try:
            cv2.destroyAllWindows()
        except Exception:
            pass

    print('face_rec: follow stopped')


def resolve_name(name):
    """把话题上的人名解析成训练集里的类别名（支持别名，如 sunxc -> sunxiaochuan）。"""
    aliases = rospy.get_param('~aliases', {'sunxc': 'sunxiaochuan'})
    if name in aliases:
        return aliases[name]
    return name


def callback(msg):
    global LAST_FINISH
    now = time.time()
    if now - LAST_FINISH < REARM_DELAY:
        rospy.loginfo('face_rec: ignoring /auto_face within %.1fs cooldown' % REARM_DELAY)
        return
    # rospy 每个回调一个线程：重复说“抓”会并发进来抢同一台摄像头，这里只允许一个跟随
    if not FOLLOW_LOCK.acquire(False):
        rospy.loginfo('face_rec: already following, ignore /auto_face')
        return
    try:
        target_name = resolve_name(msg.data)
        rospy.loginfo('face_rec: target = %s' % target_name)
        follow(target_name)
    finally:
        LAST_FINISH = time.time()
        FOLLOW_LOCK.release()


def load_model(face_data):
    global NAMES, MODEL
    names, X, y = read_images(face_data)
    if not X:
        rospy.logfatal('face_rec: no training images under %s' % face_data)
        sys.exit(1)
    if len(set(im.shape for im in X)) != 1:
        rospy.logfatal('face_rec: training images have inconsistent sizes')
        sys.exit(1)
    y = np.asarray(y, dtype=np.int32)
    model = cv2.face.LBPHFaceRecognizer_create()
    model.train(np.asarray(X), y)
    NAMES = names
    MODEL = model
    rospy.loginfo('face_rec: classes=%s samples=%d' % (names, len(X)))


def main():
    global CFG, FACE_CASCADE, PUB, CONFIDENCE_THRESHOLD, REARM_DELAY

    rospy.init_node('face_detector')

    CFG = build_cfg()
    CONFIDENCE_THRESHOLD = float(rospy.get_param('~confidence_threshold', 50.0))
    REARM_DELAY = float(rospy.get_param('~rearm_delay', 5.0))
    if CFG['near_ratio'] <= CFG['far_ratio']:
        rospy.logwarn('face_rec: near_ratio <= far_ratio, fallback to 0.34 / 0.12')
        CFG['near_ratio'], CFG['far_ratio'] = 0.34, 0.12

    face_data = rospy.get_param('~face_data', os.path.join(package_dir(), 'data'))
    if not os.path.isdir(face_data):
        rospy.logfatal('face_rec: face_data not found: %s' % face_data)
        sys.exit(1)

    cascade_path = find_cascade(rospy.get_param('~cascade', ''))
    if not cascade_path:
        rospy.logfatal('face_rec: cannot find %s' % CASCADE_NAME)
        sys.exit(1)
    FACE_CASCADE = cv2.CascadeClassifier(cascade_path)
    if FACE_CASCADE.empty():
        rospy.logfatal('face_rec: cannot load cascade %s' % cascade_path)
        sys.exit(1)

    if not hasattr(cv2, 'face') or not hasattr(cv2.face, 'LBPHFaceRecognizer_create'):
        rospy.logfatal('face_rec: cv2.face.LBPHFaceRecognizer_create not available; '
                       'install opencv-contrib-python')
        sys.exit(1)

    load_model(face_data)

    PUB = rospy.Publisher(CFG['cmd_topic'], Twist, queue_size=1)
    rospy.on_shutdown(publish_stop)
    rospy.Subscriber('auto_face', String, callback, queue_size=1)
    rospy.loginfo('face_rec: ready, waiting for /auto_face')

    rospy.spin()


if __name__ == '__main__':
    main()
