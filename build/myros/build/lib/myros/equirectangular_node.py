#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image, CompressedImage 
import cv2
from cv_bridge import CvBridge, CvBridgeError
import numpy as np
import sys

# 高速化用LUT作成関数（解像度は1280x640のまま維持）
def _create_theta_s_lut_fast():
    # 画像サイズを変更したい場合はここを修正
    OUT_COLS = 1280
    OUT_ROWS = 640 
    
    DST_X = float(OUT_COLS)
    DST_Y = DST_X / 2.0
    
    SRC_CX1 = DST_X / 4.0
    SRC_CX2 = DST_X - SRC_CX1
    SRC_CY = DST_X / 4.0
    SRC_R = 0.884 * DST_X / 4.0
    SRC_RX = SRC_R * 1.00
    SRC_RY = SRC_R * 1.00

    x = np.arange(OUT_COLS, dtype=np.float32)
    y = np.arange(OUT_ROWS, dtype=np.float32)
    X, Y = np.meshgrid(x, y)

    ph1 = np.pi * X / DST_Y 
    th1 = np.pi * Y / DST_Y 
    
    sin_th1 = np.sin(th1)
    cos_th1 = np.cos(th1)
    
    x1 = sin_th1 * np.cos(ph1)
    y1 = sin_th1 * np.sin(ph1)
    z1 = cos_th1

    ph2 = np.arccos(-x1)
    denom = np.sqrt(y1 * y1 + z1 * z1)
    th2 = np.where(denom == 0, 0.0, np.arccos(-z1 / (denom + 1e-6)))
    th2 = np.where(y1 >= 0, th2, -th2)

    xmap = np.zeros((OUT_ROWS, OUT_COLS), np.float32)
    ymap = np.zeros((OUT_ROWS, OUT_COLS), np.float32)

    mask_front = (ph2 < np.pi / 2)
    
    r0_f = ph2 / (np.pi / 2)
    xmap = np.where(mask_front, SRC_RX * r0_f * np.cos(th2) + SRC_CX1, xmap)
    ymap = np.where(mask_front, SRC_RY * r0_f * np.sin(th2) + SRC_CY, ymap)
    
    r0_b = (np.pi - ph2) / (np.pi / 2)
    xmap = np.where(~mask_front, SRC_RX * r0_b * np.cos(np.pi - th2) + SRC_CX2, xmap)
    ymap = np.where(~mask_front, SRC_RY * r0_b * np.sin(np.pi - th2) + SRC_CY, ymap)

    return xmap, ymap

class EquirectangularNode(Node):
    def __init__(self):
        super().__init__('equirectangular_node')
        
        print("[INIT] Node starting... Generating LUT...", flush=True)
        try:
            self.map1, self.map2 = _create_theta_s_lut_fast()
            print(f"[INIT] LUT generated. Shape: {self.map1.shape}", flush=True)
        except Exception as e:
            self.get_logger().error(f'LUT Error: {e}')
            return

        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        # 受信: カメラからは「圧縮画像」を受け取る
        self.subscription = self.create_subscription(
            CompressedImage,
            '/image_compressed/compressed', 
            self.listener_callback,
            qos_profile) 
        
        # 送信: パノラマ画像は「非圧縮 (Raw)」で送る
        self.publisher_ = self.create_publisher(
            Image,
            'equirectangular/image_raw',
            qos_profile)
            
        self.bridge = CvBridge()
        print("[INIT] Ready. Publishing RAW images.", flush=True)

    def listener_callback(self, msg):
        try:
            # 1. 解凍 (Decode)
            cv_image = self.bridge.compressed_imgmsg_to_cv2(msg, "bgr8")
        except CvBridgeError as e:
            self.get_logger().error(f'Decode Error: {e}')
            return

        # 2. 変換 (Process)
        processed_image = cv2.remap(
            cv_image, 
            self.map1, 
            self.map2, 
            cv2.INTER_NEAREST,
            borderMode=cv2.BORDER_CONSTANT
        )

        # 3. メッセージ変換 & 送信 (非圧縮)
        try:
            out_msg = self.bridge.cv2_to_imgmsg(processed_image, "bgr8")
            out_msg.header = msg.header
            self.publisher_.publish(out_msg)
        except CvBridgeError as e:
            self.get_logger().error(f'Conversion Error: {e}')
    
    def destroy_node(self):
        super().destroy_node()

def main(args=None):
    sys.stdout.reconfigure(line_buffering=True)
    rclpy.init(args=args)
    node = EquirectangularNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()