import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from sensor_msgs.msg import LaserScan, Image
from std_msgs.msg import Float32
from cv_bridge import CvBridge
import cv2
import numpy as np
import math
from collections import deque
import csv
import datetime
import os

try:
    from yolo_msgs.msg import DetectionArray
    MSG_TYPE = "yolo_msgs"
except ImportError:
    from vision_msgs.msg import Detection2DArray as DetectionArray
    MSG_TYPE = "vision_msgs"

# ==========================================
# 人物距離計測・色分け・複数Topic配信ノード (Detection対応版)
# ==========================================
class HumanDistanceNode(Node):
    def __init__(self):
        super().__init__('human_distance_node')

        # パラメータ設定 (デフォルトを /yolo/detection に変更)
        self.declare_parameter('lidar_camera_offset_deg', -97.0)
        self.declare_parameter('camera_fov_deg', 360.0) 
        self.declare_parameter('invert_rotation', True)
        self.declare_parameter('roi_margin_ratio', 0.05)
        self.declare_parameter('image_width', 1280)
        self.declare_parameter('yolo_topic', '/yolo/detection') 
        self.declare_parameter('search_margin_deg', 10.0)
        self.declare_parameter('log_save_dir', '.')

        self.offset_deg = self.get_parameter('lidar_camera_offset_deg').value
        self.camera_fov = self.get_parameter('camera_fov_deg').value
        self.invert_rotation = self.get_parameter('invert_rotation').value
        self.roi_margin_ratio = self.get_parameter('roi_margin_ratio').value
        self.img_width = self.get_parameter('image_width').value
        self.yolo_topic_name = self.get_parameter('yolo_topic').value
        self.search_margin_deg = self.get_parameter('search_margin_deg').value
        self.log_save_dir = self.get_parameter('log_save_dir').value

        self.bridge = CvBridge()
        self.dist_history = deque(maxlen=5)
        
        self.start_time = -1.0
        self.cnt_total_frames = 0
        self.cnt_yolo_success = 0
        self.cnt_yolo_fail = 0
        self.cnt_lidar_success = 0      # 成功：点群あり
        self.cnt_lidar_fail_nodist = 0  # 失敗：点群なし

        # ログ設定
        now_str = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
        full_dir_path = os.path.expanduser(self.log_save_dir)
        if not os.path.exists(full_dir_path):
            try:
                os.makedirs(full_dir_path)
            except OSError:
                full_dir_path = "."
        
        self.csv_filename = f'frame_log_distance_{now_str}.csv'
        self.csv_filepath = os.path.join(full_dir_path, self.csv_filename)
        self.report_filename = f'summary_report_distance_{now_str}.txt'
        self.report_filepath = os.path.join(full_dir_path, self.report_filename)

        try:
            self.log_file = open(self.csv_filepath, 'w', newline='')
            self.csv_writer = csv.writer(self.log_file)
            self.csv_writer.writerow([
                'Timestamp', 'Elapsed_Time', 'Frame_Status',
                'Person_Count', 'Target_ID',
                'Raw_Distance(m)', 'Angle(deg)',
                'Result_Msg', 'Failure_Cause'
            ])
            self.get_logger().info(f"Logging to: {self.csv_filepath}")
        except Exception as e:
            self.get_logger().error(f"Log error: {e}")
            self.log_file = None

        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            durability=DurabilityPolicy.VOLATILE
        )

        self.img_sub = self.create_subscription(Image, 'equirectangular/image_raw', self.image_callback, qos_profile)
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, qos_profile)
        self.detection_sub = self.create_subscription(DetectionArray, self.yolo_topic_name, self.detection_callback, qos_profile)

        # 最も近い人、次に近い人のTopicを作成
        self.closest_dist_pub = self.create_publisher(Float32, '/closest_human_distance', 10)
        self.second_closest_dist_pub = self.create_publisher(Float32, '/second_closest_human_distance', 10)
        
        self.result_pub = self.create_publisher(Image, '/detection_debug', 10)
        self.human_scan_pub = self.create_publisher(LaserScan, '/human_scan_debug', 10)
        
        self.latest_scan = None
        self.latest_image = None
        self.scan_ranges = []
        self.has_received_scan = False
        self.has_received_image = False
        self.has_received_yolo = False

    def scan_callback(self, msg):
        self.latest_scan = msg
        self.scan_ranges = np.array(msg.ranges)
        if not self.has_received_scan:
            self.has_received_scan = True

    def image_callback(self, msg):
        try:
            self.latest_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
            if not self.has_received_image:
                self.has_received_image = True
        except Exception: pass

    def get_angle_from_pixel(self, x):
        if self.img_width == 0: return 0.0
        ratio = (x - (self.img_width / 2.0)) / self.img_width
        angle = ratio * self.camera_fov
        if self.invert_rotation: angle *= -1.0
        return angle

    def angle_to_lidar_index(self, cam_angle_deg, total_scan_indices):
        corrected_angle_deg = cam_angle_deg + self.offset_deg
        angle_rad = math.radians(corrected_angle_deg)
        angle_rad = math.atan2(math.sin(angle_rad), math.cos(angle_rad))
        
        if self.latest_scan:
            diff = angle_rad - self.latest_scan.angle_min
            diff = math.atan2(math.sin(diff), math.cos(diff))
            if diff < 0: diff += 2 * math.pi
            index = int(diff / self.latest_scan.angle_increment)
            return index % total_scan_indices
        return 0

    def calculate_robust_distance_with_indices(self, t_ranges):
        valid_mask = (t_ranges > 0.05) & (t_ranges < self.latest_scan.range_max)
        valid_ranges = t_ranges[valid_mask]
        valid_indices = np.where(valid_mask)[0] 
        
        if len(valid_ranges) == 0:
            return float('inf'), []

        final_dist = float(np.min(valid_ranges))
        min_arg = np.argmin(valid_ranges)
        best_indices_list = [valid_indices[min_arg]]

        return final_dist, best_indices_list

    def detection_callback(self, msg):
        if not self.has_received_yolo:
            self.get_logger().info(f"YOLO data received! Detections: {len(msg.detections)} (OK)")
            self.has_received_yolo = True

        if self.latest_scan is None or self.latest_image is None:
            return

        now_sec = self.get_clock().now().nanoseconds / 1e9
        self.cnt_total_frames += 1
        frame_status = "UNKNOWN"
        failure_cause = "NONE"

        result_frame = self.latest_image.copy()
        h, w, _ = result_frame.shape
        total_points = len(self.scan_ranges)
        temp_scan_ranges = np.zeros(total_points, dtype=np.float32)

        raw_person_list = []
        current_ids = []
        
        detections = msg.detections if hasattr(msg, 'detections') else []

        person_detections = []
        for i, detection in enumerate(detections):
            try:
                # デフォルトのID（トラッキングがない場合のフォールバック）
                yolo_id = f"det_{i}"
                class_name = ""
                
                if hasattr(detection, 'class_name'): class_name = detection.class_name
                if hasattr(detection, 'tracking_id') and str(detection.tracking_id) != "": 
                    yolo_id = str(detection.tracking_id)
                elif hasattr(detection, 'id') and not hasattr(detection, 'results') and str(detection.id) != "": 
                    yolo_id = str(detection.id)
                
                if hasattr(detection, 'results') and len(detection.results) > 0:
                    result = detection.results[0]
                    if hasattr(result, 'hypothesis') and hasattr(result.hypothesis, 'class_id'):
                        class_name = result.hypothesis.class_id
                    elif hasattr(result, 'id'):
                        class_name = result.id 
                    if hasattr(detection, 'id') and str(detection.id) != "":
                        yolo_id = str(detection.id)
                
                is_person = False
                if "person" in str(class_name).lower() or "person" in str(yolo_id).lower() or class_name == "0" or class_name == 0:
                    # YOLOのクラスID 0 は通常 person
                    is_person = True
                
                # トピックから「人間のみ」を抽出している場合はすべて許容する（条件緩和）
                if is_person or MSG_TYPE == "yolo_msgs": 
                    person_detections.append((detection, yolo_id))
            except: continue

        if len(person_detections) == 0:
            self.cnt_yolo_fail += 1
            frame_status = "YOLO_FAIL"
            failure_cause = "No Person Detected"
            self._write_log(now_sec, frame_status, 0, "", 0.0, 0.0, "", failure_cause)
            self._draw_overlay_stats(result_frame)
            self.result_pub.publish(self.bridge.cv2_to_imgmsg(result_frame, "bgr8"))
            self.closest_dist_pub.publish(Float32(data=-1.0))
            self.second_closest_dist_pub.publish(Float32(data=-1.0))
            return

        self.cnt_yolo_success += 1
        frame_has_valid_lidar = False

        for (detection, yolo_id) in person_detections:
            try:
                if hasattr(detection, 'bbox'): bbox = detection.bbox
                else: continue
                if hasattr(bbox, 'center'):
                    cx, cy = bbox.center.x if hasattr(bbox.center, 'x') else bbox.center.position.x, bbox.center.y if hasattr(bbox.center, 'y') else bbox.center.position.y
                elif hasattr(bbox, 'x'): cx, cy = bbox.x, bbox.y
                else: continue
                if hasattr(bbox, 'size'):
                    size_x, size_y = bbox.size.x if hasattr(bbox.size, 'x') else bbox.size.size_x, bbox.size.y if hasattr(bbox.size, 'y') else bbox.size.size_y
                elif hasattr(bbox, 'size_x'): size_x, size_y = bbox.size_x, bbox.size_y
                else: size_x, size_y = 100, 200
                x1 = int(cx - size_x/2); x2 = int(cx + size_x/2)
                y1 = int(cy - size_y/2); y2 = int(cy + size_y/2)
            except: continue

            x1 = max(0, x1); x2 = min(w, x2)
            if (x2 - x1) <= 0: continue
            current_ids.append(yolo_id)

            center_x_pixel = (x1 + x2) / 2.0
            angle_center_deg = self.get_angle_from_pixel(center_x_pixel)

            margin = (x2 - x1) * self.roi_margin_ratio
            roi_x1 = int(x1 + margin); roi_x2 = int(x2 - margin)
            if roi_x1 >= roi_x2: roi_x1, roi_x2 = x1, x2
            
            expand_px = (self.search_margin_deg / self.camera_fov) * self.img_width
            idx_s = self.angle_to_lidar_index(self.get_angle_from_pixel(roi_x1 - expand_px), total_points)
            idx_e = self.angle_to_lidar_index(self.get_angle_from_pixel(roi_x2 + expand_px), total_points)
            
            if self.invert_rotation: idx_s, idx_e = idx_e, idx_s

            if idx_s < idx_e:
                t_ranges = self.scan_ranges[idx_s:idx_e+1]
                indices_map = np.arange(idx_s, idx_e+1)
            elif idx_s > idx_e:
                part1 = self.scan_ranges[idx_s:]
                part2 = self.scan_ranges[:idx_e+1]
                t_ranges = np.concatenate((part1, part2))
                indices_map = np.concatenate((np.arange(idx_s, total_points), np.arange(0, idx_e+1)))
            else:
                t_ranges = np.array([self.scan_ranges[idx_s]])
                indices_map = np.array([idx_s])

            raw_dist, fg_indices = self.calculate_robust_distance_with_indices(t_ranges)
            
            if raw_dist == float('inf'):
                status_txt = "NO_PTS"
                info_text = "NoPoints"
            else:
                frame_has_valid_lidar = True
                status_txt = "OK"
                info_text = f"Raw:{raw_dist:.2f}m"

            if raw_dist != float('inf') and len(fg_indices) > 0:
                for loc_idx in fg_indices:
                    temp_scan_ranges[indices_map[loc_idx]] = t_ranges[loc_idx]

            raw_person_list.append({
                'id': yolo_id,
                'raw': raw_dist,
                'angle': angle_center_deg,
                'bbox': (x1, y1, x2, y2),
                'status': status_txt,
                'info_text': info_text,
                'rank': -1 # 初期ランク
            })

        # -----------------------------------------------------------------
        # 距離順にランキング (点群がない人=float('inf') は除く)
        valid_people = [p for p in raw_person_list if p['raw'] != float('inf')]
        valid_people.sort(key=lambda x: x['raw'])
        
        for i, p in enumerate(valid_people):
            p['rank'] = i # 0番目が最も近い、1番目が次に近い...

        target_log = valid_people[0] if len(valid_people) > 0 else (raw_person_list[0] if len(raw_person_list) > 0 else None)

        if frame_has_valid_lidar:
            self.cnt_lidar_success += 1
            frame_status = "SUCCESS"
        else:
            frame_status = "LIDAR_FAIL"
            self.cnt_lidar_fail_nodist += 1
            failure_cause = "No Points"

        p_id = target_log['id'] if target_log else "None"
        r_d = target_log['raw'] if target_log else 0.0
        ang = target_log['angle'] if target_log else 0.0
        inf = target_log['info_text'] if target_log else ""
        c = "None" if frame_status == "SUCCESS" else failure_cause
        
        self._write_log(now_sec, frame_status, len(raw_person_list), p_id, r_d, ang, inf, c)

        self._draw_overlay_stats(result_frame)

        # -----------------------------------------------------------------
        # 描画処理 (ランキングに基づく色分け)
        for p in raw_person_list:
            x1, y1, x2, y2 = p['bbox']

            if p['rank'] == 0:
                color = (0, 0, 255)      # 赤: 最も近い
                rank_str = "Closest"
            elif p['rank'] == 1:
                color = (0, 255, 0)      # 緑: 次に近い
                rank_str = "2nd Closest"
            else:
                color = (255, 0, 0)      # 青: 3番目以降、もしくは点群なし
                rank_str = p['status'] if p['rank'] == -1 else "Other"

            cv2.rectangle(result_frame, (x1, y1), (x2, y2), color, 2)
            
            # tracking_idが無い場合はID表示を簡略化
            id_text = p['id'] if not p['id'].startswith('det_') else "N/A"
            label1 = f"ID:{id_text} [{rank_str}]"
            label2 = f"Dist:{p['raw']:.2f}m" if p['raw'] != float('inf') else "Dist: --"
            cv2.putText(result_frame, label1, (x1, y1-25), cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 2)
            cv2.putText(result_frame, label2, (x1, y1-10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 2)
        
        # -----------------------------------------------------------------
        # Publish処理 (最も近い人と2番目に近い人の距離)
        closest_dist = -1.0
        second_closest_dist = -1.0

        if len(valid_people) > 0:
            closest_dist = float(valid_people[0]['raw'])
        if len(valid_people) > 1:
            second_closest_dist = float(valid_people[1]['raw'])

        self.closest_dist_pub.publish(Float32(data=closest_dist))
        self.second_closest_dist_pub.publish(Float32(data=second_closest_dist))

        self.result_pub.publish(self.bridge.cv2_to_imgmsg(result_frame, "bgr8"))
        
        scan_msg = LaserScan()
        scan_msg.header = self.latest_scan.header
        scan_msg.angle_min = self.latest_scan.angle_min
        scan_msg.angle_increment = self.latest_scan.angle_increment
        scan_msg.ranges = temp_scan_ranges.tolist()
        self.human_scan_pub.publish(scan_msg)

    def _write_log(self, ts, st, cnt, pid, raw, ang, info, cause):
        if not self.log_file: return
        if self.start_time < 0: self.start_time = ts
        el = max(0, ts - self.start_time)
        time_str = str(datetime.timedelta(seconds=el))
        try:
            self.csv_writer.writerow([
                f"{ts:.3f}", time_str, st, cnt, pid, 
                f"{raw:.3f}", f"{ang:.1f}", info, cause
            ])
        except: pass

    def _draw_overlay_stats(self, img):
        overlay = img.copy()
        cv2.rectangle(overlay, (0, 0), (380, 160), (0, 0, 0), -1)
        cv2.addWeighted(overlay, 0.6, img, 0.4, 0, img)

        if self.cnt_total_frames == 0: return
        rate_yolo_ok = (self.cnt_yolo_success / self.cnt_total_frames) * 100.0
        if self.cnt_yolo_success > 0:
            rate_lidar_ok = (self.cnt_lidar_success / self.cnt_yolo_success) * 100.0
            rate_lidar_fail_nodist = (self.cnt_lidar_fail_nodist / self.cnt_yolo_success) * 100.0
        else:
            rate_lidar_ok = 0.0; rate_lidar_fail_nodist = 0.0

        lines = [
            f"Frames: {self.cnt_total_frames}",
            f"YOLO OK: {rate_yolo_ok:.1f}% ({self.cnt_yolo_success})",
            f"LiDAR OK: {rate_lidar_ok:.1f}% ({self.cnt_lidar_success})",
            f" Fail(NoPt): {rate_lidar_fail_nodist:.1f}%"
        ]
        for i, l in enumerate(lines):
            c = (0, 255, 0) if "LiDAR OK" in l else (255, 255, 255)
            cv2.putText(img, l, (10, 30 + i*30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, c, 2)

    def destroy_node(self):
        if hasattr(self, 'report_filepath'):
            try:
                with open(self.report_filepath, 'w') as f:
                    f.write("=== Human Detection & Distance Report ===\n")
                    f.write(f"Timestamp: {datetime.datetime.now()}\n")
                    f.write(f"Total Frames Processed: {self.cnt_total_frames}\n\n")
                    
                    if self.cnt_total_frames > 0:
                        y_ok_rate = self.cnt_yolo_success / self.cnt_total_frames
                        
                        f.write(f"1. Human Region Detection (YOLO)\n")
                        f.write(f"   Success: {self.cnt_yolo_success} ({y_ok_rate*100:.2f}%)\n")
                        f.write(f"   Failure: {self.cnt_yolo_fail} ({self.cnt_yolo_fail/self.cnt_total_frames*100:.2f}%)\n\n")
                        
                        if self.cnt_yolo_success > 0:
                            l_ok_rate = self.cnt_lidar_success / self.cnt_yolo_success
                            l_ng_nodist = self.cnt_lidar_fail_nodist / self.cnt_yolo_success
                            
                            f.write(f"2. Point Cloud Extraction Accuracy (Condition: YOLO Success)\n")
                            f.write(f"   -------------------------------------------------\n")
                            f.write(f"   Success (Has Points): {self.cnt_lidar_success} ({l_ok_rate*100:.2f}%)\n")
                            f.write(f"   Failure (No Points) : {self.cnt_lidar_fail_nodist} ({l_ng_nodist*100:.2f}%)\n")
                            
                            total_success_rate = self.cnt_lidar_success / self.cnt_total_frames
                            f.write(f"\n--- Overall System Performance ---\n")
                            f.write(f"   Total Success Rate: {total_success_rate*100:.2f}%\n")
                    else:
                        f.write("No frames processed.\n")
                        
                self.get_logger().info(f"Report saved to: {self.report_filepath}")
            except Exception as e:
                self.get_logger().error(f"Failed to save report: {e}")

        if hasattr(self, 'log_file') and self.log_file:
            self.log_file.close()
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = HumanDistanceNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()