#!/usr/bin/env python3
"""
stamp_arrival_republisher.py — بازنشر ابرهای سنسور با stamp زمان دریافت (دامنه /clock)

چرا:
  bagهایی که سنسورهایشان کلاک آزاد دارند، offset ثابت و حتی drift بین
  سنسورها را نشان می‌دهند (Δ در لاگ [FUSION] بین 0 و ~800ms نوسان می‌کند).
  shift ثابت (lidar_stamp_shift_ms) چنین خطایی را جبران نمی‌کند. تنها راه
  قطعی: جایگزین کردن stamp هر پیام با زمان دریافت آن، یعنی دامنه /clock
  و rate مشترک (rate پخش bag).

  ⚠️ با use_sim_time:=true مقدار now() همان /clock است و همهٔ سنسورها
     هم‌دامنه و هم‌نرخ می‌شوند. به‌همین دلیل برای بگِ متحرک باید
     motion_compensation=false بماند (همان هشدار داخل YAML شما).

usage:
  ros2 run fusion_obstacle stamp_arrival_republisher.py --ros-args -p use_sim_time:=true

پارامترها:
  topics : لیست topicهای ورودی
           پیش‌فرض: ['/airy1/points', '/airy2/points',
                     '/camera/camera/depth/color/points']
  prefix : پیشوند topic خروجی (پیش‌فرض '/fix')

  خروجی: /fix/airy1/points , /fix/airy2/points , /fix/camera/camera/depth/color/points

نکته: اگر stamp_doctor.py خودتان همین کار را می‌کند، این اسکریپت لازم نیست؛
      ابتدا با 'ros2 topic info /fix/airy1/points' چک کنید ناشر /fix کیست و
      با 'ros2 topic echo --once /fix/airy1/points --field header.stamp' در کنار
      '/clock' ببینید آیا stampها هم‌دامنهٔ /clock هستند یا نه.
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2


class ArrivalStampRepublisher(Node):
    def __init__(self):
        super().__init__('stamp_arrival_republisher')

        self.declare_parameter('topics', [
            '/airy1/points',
            '/airy2/points',
            '/camera/camera/depth/color/points',
        ])
        self.declare_parameter('prefix', '/fix')

        topics = self.get_parameter('topics').value
        prefix = self.get_parameter('prefix').value

        self._pubs = {}
        for t in topics:
            out_topic = prefix + t
            self._pubs[t] = self.create_publisher(PointCloud2, out_topic, 10)
            self.create_subscription(
                PointCloud2, t,
                lambda msg, topic=t: self._cb(msg, topic),
                10)
            self.get_logger().info(f'{t}  ->  {out_topic}  (arrival stamp)')

        self._clock_ready = False

    def _cb(self, msg, topic):
        now = self.get_clock().now()
        if now.nanoseconds == 0:
            # /clock هنوز نرسیده — اولین تیک‌ها را دور نریز (bag شروع نشده)
            if not self._clock_ready:
                self.get_logger().warn('waiting for /clock ... (stamp not set)', once=True)
            return
        self._clock_ready = True
        msg.header.stamp = now.to_msg()
        self._pubs[topic].publish(msg)


def main():
    rclpy.init()
    node = ArrivalStampRepublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
