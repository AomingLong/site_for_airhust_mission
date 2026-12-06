#!/usr/bin/env python3
import os
import rospy
import cv2
import numpy as np
from std_msgs.msg import String, Float32, Int32, Empty
from sensor_msgs.msg import Image
from geometry_msgs.msg import PoseStamped
from cv_bridge import CvBridge
from mavros_msgs.msg import State, PositionTarget
from mavros_msgs.srv import SetMode, CommandBool

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PAD_DIR = os.path.join(PKG, "models")
BRANDS = ["doubao", "pangu", "qianwen"]

CROP = 220
SIZE = 256
MIN_SCORE = 0.85
MIN_GAP = 0.15
PROCESS_EVERY = 3
# 俯视相机画面里二维码可能只有几十像素见方，面积阈值不能太高；
# 离线 1024 贴图面积 54 万，运行时缩到画面里通常几千，3000 偏严。
QR_MIN_AREA = 500.0
QR_VOTES = 2
# 到达二维码上方后先悬停这么久，优先等视觉解码，再退回话题真值
QR_WAIT_VISION = 4.0

QR_POS = (13.0, 0.0)
QR_H = 1.2
PAD_POS = [(15.0, -2.0), (15.0, 0.0), (15.0, 2.0)]
PAD_H = 1.2
TRANSIT_H = 2.2
LAND_H = 0.45
SCAN_HOLD = 3.0
REACH_TOL = 0.3
CLIMB_IF_X_LT = 10.0
VIS_PHASE = 5

# 位置 XYZ 受控，速度/加速度/yaw_rate 忽略。
# 额外置 IGNORE_YAW(1024)：任务书 4.4 对视觉阶段机头朝向无要求，
# 不再每帧把 yaw 拧向 0，保持当前朝向，避免降落时机身斜着停。
# 位定义: 1=PX 2=PY 4=PZ 8=VX 16=VY 32=VZ 64=AFX 128=AFY 256=AFZ
#         512=FORCE 1024=YAW 2048=YAW_RATE
TYPE_MASK = 2552 | 1024  # = 3576

bridge = CvBridge()
hists = {}
qr_detector = None
qr_votes = {}
frame_count = 0

state = State()
cur = PoseStamped()
phase = -1
qr_text = ""
topic_qr = ""
pad_id = ""
pad_score = 0.0

pub_sp = None
pub_qr = None
pub_pad = None
pub_score = None
pub_dbg = None
pub_done = None
set_mode = None
arm_srv = None


def to_imgmsg(bgr):
    msg = Image()
    msg.height = bgr.shape[0]
    msg.width = bgr.shape[1]
    msg.encoding = "bgr8"
    msg.is_bigendian = 0
    msg.step = bgr.shape[1] * 3
    msg.data = bgr.tobytes()
    return msg


def hist_of(bgr):
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, np.array([0, 25, 0], np.uint8),
                       np.array([180, 255, 255], np.uint8))
    if cv2.countNonZero(mask) < 500:
        mask = None
    h = cv2.calcHist([hsv], [0, 1], mask, [32, 32], [0, 180, 0, 256])
    cv2.normalize(h, h, 0, 1, cv2.NORM_MINMAX)
    return h


def load_templates():
    for n in BRANDS:
        p = os.path.join(PAD_DIR, "pad_" + n, "materials", "textures", "pad_" + n + ".png")
        im = cv2.imread(p)
        if im is None:
            rospy.logwarn("模板读不到: %s" % p)
            continue
        hists[n] = hist_of(cv2.resize(im, (SIZE, SIZE)))
    rospy.loginfo("加载模板 %d 个: %s" % (len(hists), list(hists.keys())))


def state_cb(msg):
    global state
    state = msg


def pose_cb(msg):
    global cur
    cur = msg


def phase_cb(msg):
    global phase
    if msg.data != phase:
        phase = msg.data
        rospy.loginfo("收到 phase = %d" % phase)


def topic_qr_cb(msg):
    global topic_qr
    if msg.data and msg.data != topic_qr:
        topic_qr = msg.data
        rospy.loginfo("话题真值: %s" % topic_qr)


def make_sp(x, y, z, yaw=0.0):
    sp = PositionTarget()
    sp.header.stamp = rospy.Time.now()
    sp.coordinate_frame = PositionTarget.FRAME_LOCAL_NED
    sp.type_mask = TYPE_MASK
    sp.position.x = x
    sp.position.y = y
    sp.position.z = z
    sp.yaw = yaw
    return sp


def _qr_try(cand):
    """对单个候选图尝试解码，返回 (text, area) 或 (None, 0)。"""
    # 先试多码检测，再试单码
    try:
        ok, texts, pts, _ = qr_detector.detectAndDecodeMulti(cand)
    except Exception:
        ok, texts, pts = False, (), None
    if ok and texts:
        for i, t in enumerate(texts):
            if t and len(t) >= 3:
                area = (cv2.contourArea(pts[i].astype(np.float32))
                        if pts is not None and i < len(pts) else 0.0)
                if area >= QR_MIN_AREA:
                    return t, area
    try:
        t, p, _ = qr_detector.detectAndDecode(cand)
    except Exception:
        t, p = "", None
    if t and len(t) >= 3 and p is not None:
        area = cv2.contourArea(p.astype(np.float32))
        if area >= QR_MIN_AREA:
            return t, area
    return None, 0.0


def decode_qr(frame):
    """多尺度 + 多种朝向尝试，应对俯视相机下二维码过小/镜像。"""
    global qr_text
    # 生成候选：原图、2x/3x 放大、以及各自水平镜像
    cands = []
    h, w = frame.shape[:2]
    for scale in (1, 2, 3):
        im = frame if scale == 1 else cv2.resize(
            frame, (w * scale, h * scale), interpolation=cv2.INTER_CUBIC)
        cands.append(im)
        cands.append(cv2.flip(im, 1))     # 镜像兜底
    found, area = None, 0.0
    for cand in cands:
        t, a = _qr_try(cand)
        if t is not None:
            found, area = t, a
            break
    if found is None:
        qr_votes.clear()
        return
    qr_votes[found] = qr_votes.get(found, 0) + 1
    if qr_votes[found] >= QR_VOTES and found != qr_text:
        qr_text = found
        rospy.loginfo("视觉解码: %s（连续 %d 帧, 面积 %.0f）" % (
            found, qr_votes[found], area))
        pub_qr.publish(String(data=found))


def image_cb(msg):
    global frame_count, pad_id, pad_score
    frame_count += 1
    try:
        frame = bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
    except Exception as e:
        rospy.logwarn("取图失败: %s" % e)
        return
    if frame_count % PROCESS_EVERY != 0:
        return

    decode_qr(frame)

    h, w = frame.shape[:2]
    x0 = w // 2 - CROP // 2
    y0 = h // 2 - CROP // 2
    crop = cv2.resize(frame[y0:y0 + CROP, x0:x0 + CROP], (SIZE, SIZE))
    ch = hist_of(crop)

    scores = {}
    for n, th in hists.items():
        scores[n] = float(cv2.compareHist(th, ch, cv2.HISTCMP_CORREL))
    order = sorted(scores.items(), key=lambda kv: -kv[1])
    best, top = order[0]
    second = order[1][1] if len(order) > 1 else 0.0
    ok = top >= MIN_SCORE and (top - second) >= MIN_GAP
    pad_id = best if ok else ""
    pad_score = top

    pub_pad.publish(String(data=pad_id))
    pub_score.publish(Float32(data=top))

    if frame_count % 60 == 0:
        rospy.loginfo("平台 %s | 判定=%s | 视觉码=%s 话题码=%s" % (
            " ".join("%s:%.2f" % (k, v) for k, v in order),
            pad_id if pad_id else "未定",
            qr_text if qr_text else "-", topic_qr if topic_qr else "-"))

    cv2.rectangle(frame, (x0, y0), (x0 + CROP, y0 + CROP), (0, 255, 0), 2)
    txt = " ".join("%s:%.2f" % (k, v) for k, v in order)
    cv2.putText(frame, txt, (8, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 3)
    cv2.putText(frame, txt, (8, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 1)
    if pad_id:
        cv2.putText(frame, pad_id.upper(), (8, 62), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 0, 0), 4)
        cv2.putText(frame, pad_id.upper(), (8, 62), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 255, 0), 2)
    if qr_text:
        cv2.putText(frame, "QR=" + qr_text, (8, 94), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 0), 4)
        cv2.putText(frame, "QR=" + qr_text, (8, 94), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 0, 255), 2)
    pub_dbg.publish(to_imgmsg(frame))


def dist(x, y, z):
    p = cur.pose.position
    return ((p.x - x) ** 2 + (p.y - y) ** 2 + (p.z - z) ** 2) ** 0.5


def run():
    rate = rospy.Rate(30)
    step = "WAIT"
    t_step = rospy.Time.now()
    target = [0.0, 0.0, QR_H]
    goal = ""
    idx = 0
    last_idx = -1
    arrived_high = False
    hold = 0
    last_srv = rospy.Time(0)

    while not rospy.is_shutdown():
        now = rospy.Time.now()

        if phase != VIS_PHASE:
            if step != "WAIT":
                rospy.loginfo("phase 离开视觉阶段，停止发 setpoint")
                step = "WAIT"
            rate.sleep()
            continue

        if step != "DONE" and (now - last_srv).to_sec() > 1.5:
            if not state.armed:
                try:
                    arm_srv(True)
                    rospy.loginfo("自动解锁")
                except Exception as e:
                    rospy.logwarn("解锁失败: %s" % e)
                last_srv = now
            elif state.mode != "OFFBOARD":
                try:
                    set_mode(custom_mode="OFFBOARD")
                    rospy.loginfo("切换 OFFBOARD")
                except Exception as e:
                    rospy.logwarn("切模式失败: %s" % e)
                last_srv = now

        if step == "WAIT":
            p = cur.pose.position
            if p.x < CLIMB_IF_X_LT:
                target = [p.x, p.y, TRANSIT_H]
                step = "GO_UP"
                t_step = now
                rospy.loginfo("起点在避障区一侧 (x=%.1f)，先爬升到 %.1f" % (p.x, TRANSIT_H))
            else:
                target = [QR_POS[0], QR_POS[1], TRANSIT_H]
                step = "GO_QR_HIGH"
                t_step = now
                rospy.loginfo("起点已在视觉区 (x=%.1f)，直接前往二维码" % p.x)

        elif step == "GO_UP":
            if dist(*target) < 0.3:
                rospy.loginfo("已到安全高度，平飞前往二维码")
                step = "GO_QR_HIGH"
                t_step = now
            elif (now - t_step).to_sec() > 25:
                rospy.logwarn("爬升超时，继续")
                step = "GO_QR_HIGH"
                t_step = now

        elif step == "GO_QR_HIGH":
            target = [QR_POS[0], QR_POS[1], TRANSIT_H]
            if dist(*target) < 0.35:
                rospy.loginfo("已到二维码上方高空，开始下降")
                step = "GO_QR"
                t_step = now
            elif (now - t_step).to_sec() > 40:
                rospy.logwarn("飞往二维码超时")
                step = "WAIT_QR"
                t_step = now

        elif step == "GO_QR":
            target = [QR_POS[0], QR_POS[1], QR_H]
            if dist(*target) < REACH_TOL:
                rospy.loginfo("到达二维码上方")
                step = "WAIT_QR"
                t_step = now
            elif (now - t_step).to_sec() > 25:
                rospy.logwarn("下降到二维码高度超时")
                step = "WAIT_QR"
                t_step = now

        elif step == "WAIT_QR":
            # 先在二维码上方悬停一小段，优先等视觉解码成功；
            # 只有视觉迟迟解不出才退回话题真值，保证测试端无真值时也能解码。
            target = [QR_POS[0], QR_POS[1], QR_H]
            if qr_text:
                goal = qr_text
            elif (now - t_step).to_sec() < QR_WAIT_VISION:
                goal = ""          # 悬停等待视觉解码
            elif topic_qr:
                goal = topic_qr
            elif (now - t_step).to_sec() > 12:
                rospy.logwarn("二维码无结果，按未知处理")
                goal = ""
                step = "SCAN"
                idx = 0
                last_idx = -1
                t_step = now
            if goal:
                rospy.loginfo("目标品牌 = %s" % goal)
                step = "SCAN"
                idx = 0
                last_idx = -1
                t_step = now

        elif step == "SCAN":
            if idx >= len(PAD_POS):
                rospy.logwarn("三个平台都扫完未命中，就地降落")
                step = "LAND"
                t_step = now
            else:
                px, py = PAD_POS[idx]
                if idx != last_idx:
                    last_idx = idx
                    arrived_high = False
                    hold = 0
                    rospy.loginfo("前往第 %d 个平台 (%.1f, %.1f)" % (idx, px, py))
                if not arrived_high:
                    target = [px, py, TRANSIT_H]
                    if dist(*target) < 0.3:
                        arrived_high = True
                        hold = 0
                        rospy.loginfo("  已到平台上方，下降识别")
                else:
                    target = [px, py, PAD_H]
                    p = cur.pose.position
                    dh = ((p.x - px) ** 2 + (p.y - py) ** 2) ** 0.5
                    if dh < 0.3 and abs(p.z - PAD_H) < 0.15:
                        hold += 1
                    else:
                        hold = 0
                    if hold >= int(SCAN_HOLD * 30) or (now - t_step).to_sec() > 25.0:
                        rospy.loginfo("  到位 (%.2f,%.2f,%.2f) 判定=%s score=%.2f" % (
                            p.x, p.y, p.z, pad_id if pad_id else "未定", pad_score))
                        if pad_id and pad_id == goal:
                            rospy.loginfo("命中目标 %s，准备降落" % goal)
                            step = "LAND"
                            t_step = now
                        else:
                            idx += 1
                            t_step = now

        elif step == "LAND":
            target = [target[0], target[1], LAND_H]
            if dist(*target) < 0.2:
                rospy.loginfo("已降到 %.2f，切换 AUTO.LAND" % LAND_H)
                for _ in range(10):
                    pub_sp.publish(make_sp(*target))
                    rate.sleep()
                try:
                    set_mode(custom_mode="AUTO.LAND")
                except Exception as e:
                    rospy.logwarn("切 AUTO.LAND 失败: %s" % e)
                rospy.loginfo("视觉任务结束，发布 /vision_done")
                pub_done.publish(Empty())
                step = "DONE"
            elif (now - t_step).to_sec() > 20:
                rospy.logwarn("降落超时，仍然发布 /vision_done")
                pub_done.publish(Empty())
                step = "DONE"

        elif step == "DONE":
            rate.sleep()
            continue

        pub_sp.publish(make_sp(*target))
        rate.sleep()


def main():
    global qr_detector, pub_sp, pub_qr, pub_pad, pub_score, pub_dbg, pub_done
    global set_mode, arm_srv, VIS_PHASE
    rospy.init_node("vision_node")
    load_templates()
    qr_detector = cv2.QRCodeDetector()

    phase_topic = rospy.get_param("~phase_topic", "/mission_phase")
    VIS_PHASE = int(rospy.get_param("~vis_phase", VIS_PHASE))

    pub_sp = rospy.Publisher("/mavros/setpoint_raw/local", PositionTarget, queue_size=10)
    pub_qr = rospy.Publisher("/vision/qr_text", String, queue_size=1, latch=True)
    pub_pad = rospy.Publisher("/vision/pad_id", String, queue_size=1, latch=True)
    pub_score = rospy.Publisher("/vision/pad_score", Float32, queue_size=1)
    pub_dbg = rospy.Publisher("/vision/debug_image", Image, queue_size=1)
    pub_done = rospy.Publisher("/vision_done", Empty, queue_size=1, latch=True)

    rospy.Subscriber("/mavros/state", State, state_cb)
    rospy.Subscriber("/mavros/local_position/pose", PoseStamped, pose_cb)
    rospy.Subscriber("/usb_cam/image_raw", Image, image_cb, queue_size=1)
    rospy.Subscriber("/mission/qr_text", String, topic_qr_cb, queue_size=1)
    rospy.Subscriber(phase_topic, Int32, phase_cb, queue_size=1)

    rospy.wait_for_service("/mavros/set_mode")
    rospy.wait_for_service("/mavros/cmd/arming")
    set_mode = rospy.ServiceProxy("/mavros/set_mode", SetMode)
    arm_srv = rospy.ServiceProxy("/mavros/cmd/arming", CommandBool)

    rospy.loginfo("视觉节点启动，phase 话题=%s，视觉阶段=%d" % (phase_topic, VIS_PHASE))
    run()


if __name__ == "__main__":
    main()

