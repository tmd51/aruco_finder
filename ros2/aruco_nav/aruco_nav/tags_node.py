"""tags_node - looks for the ArUco tags in every picture.

/tag_pictures (String, JSON), one per picture also when there is no tag in it:
    {"t": arrival time, "tags": [[id, mm ahead, mm left], ...]}
"""
import json
import threading
import time

from rclpy.node import Node
from std_msgs.msg import String

from .camera import CAM_DIR, Pictures, TagFinder, load


class TagsNode(Node):
    def __init__(self):
        super().__init__('tags_node')
        p = lambda n, d: self.declare_parameter(n, d).value       # noqa: E731
        cam, fps = load(p('cam_dir', CAM_DIR)), p('fps', 10)
        self.finder, self.pub = TagFinder(cam), self.create_publisher(String, 'tag_pictures', 10)
        self.n, self.t0, self.said, self.run = 0, time.monotonic(), False, True
        self.pics = Pictures(cam['w'], cam['h'], fps, lambda: self.get_clock().now().nanoseconds * 1e-9)
        self.thread = threading.Thread(target=self.loop, daemon=True)
        self.thread.start()
        self.create_timer(10.0, self.rate)

    def loop(self):
        while self.run:
            got = self.pics.get()
            if got is None:
                if self.pics.ended and self.run:
                    self.get_logger().error('the camera stopped. Is another program using it?')
                    return
                continue
            tags = self.finder.tags(got[1])
            if not self.run:
                return
            self.pub.publish(String(data=json.dumps(
                dict(t=round(got[0], 4), tags=[[i, round(f, 1), round(l, 1)] for i, f, l in tags]))))
            self.n += 1
            if not self.said:
                self.said = True
                self.get_logger().info('camera is running, %d x %d' % got[1].shape[::-1])

    def rate(self):
        dt = time.monotonic() - self.t0
        if self.n / dt < 3.0:
            self.get_logger().warning('only %.1f pictures a second' % (self.n / dt))
        self.n, self.t0 = 0, time.monotonic()

    def destroy_node(self):
        self.run = False
        self.pics.close()
        self.thread.join(2.0)
        super().destroy_node()


def main():
    from aruco_bringup.run import run
    run(TagsNode)
