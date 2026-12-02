"""Draws the start/finish line and the trajectory of each car in RViz.

- Start/finish line: green.
- First car (ego) trajectory: red.
- Second car (opponent) trajectory: blue, only when opp_odom_topic is set.
- Cars 3 and 4 trajectories: green and purple, from extra_odom_topics.

Each trajectory is cleared every time its car crosses the start line in the
forward direction, so every lap is drawn from scratch.
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav_msgs.msg import Odometry, OccupancyGrid
from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker, MarkerArray


class CarTrack:
    """Trajectory and lap counting of one car."""

    def __init__(self, name, ns, color):
        self.name = name
        self.ns = ns
        self.color = color
        self.trajectory = []
        self.prev_pos = None
        self.dist_since_lap = 0.0
        self.lap = 0
        self.lap_start_time = None


class LapVisualizer(Node):
    def __init__(self):
        super().__init__('lap_visualizer')

        # Start line pose (defaults match sim.yaml ego start pose)
        self.declare_parameter('sx', 0.0)
        self.declare_parameter('sy', 0.0)
        self.declare_parameter('stheta', 0.0)
        self.declare_parameter('odom_topic', '/ego_racecar/odom')
        # Second car; leave empty when there is only one car
        self.declare_parameter('opp_odom_topic', '')
        # More cars (e.g. /car3/odom, /car4/odom); [''] when there are none
        self.declare_parameter('extra_odom_topics', [''])
        self.declare_parameter('frame_id', 'map')
        # Half length of the start line used until the map arrives
        self.declare_parameter('default_half_width', 1.5)
        # Distance the car must travel before a crossing counts as a new lap
        self.declare_parameter('min_lap_distance', 10.0)
        # Minimum spacing between trajectory points
        self.declare_parameter('point_spacing', 0.05)
        # A jump bigger than this between odom samples means the car was reset
        self.declare_parameter('reset_jump', 2.0)

        self.sx = self.get_parameter('sx').value
        self.sy = self.get_parameter('sy').value
        self.stheta = self.get_parameter('stheta').value
        self.frame_id = self.get_parameter('frame_id').value
        self.min_lap_distance = self.get_parameter('min_lap_distance').value
        self.point_spacing = self.get_parameter('point_spacing').value
        self.reset_jump = self.get_parameter('reset_jump').value

        # Forward (along track) and lateral unit vectors of the start line
        self.fwd = (math.cos(self.stheta), math.sin(self.stheta))
        self.lat = (-math.sin(self.stheta), math.cos(self.stheta))

        default_hw = self.get_parameter('default_half_width').value
        self.left_hw = default_hw   # extent along +lat
        self.right_hw = default_hw  # extent along -lat

        map_qos = QoSProfile(depth=1,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, '/map', self.map_cb, map_qos)

        self.cars = []
        ego = CarTrack('Car 1', 'trajectory', (1.0, 0.0, 0.0))
        self.cars.append(ego)
        self.create_subscription(Odometry, self.get_parameter('odom_topic').value,
                                 lambda msg, car=ego: self.odom_cb(car, msg), 10)
        opp_topic = self.get_parameter('opp_odom_topic').value
        if opp_topic:
            opp = CarTrack('Car 2', 'trajectory_opp', (0.1, 0.4, 1.0))
            self.cars.append(opp)
            self.create_subscription(Odometry, opp_topic,
                                     lambda msg, car=opp: self.odom_cb(car, msg), 10)

        extra_colors = [(0.1, 0.8, 0.1), (0.6, 0.2, 0.9)]   # green, purple
        extra_topics = [t for t in self.get_parameter('extra_odom_topics').value if t]
        for k, topic in enumerate(extra_topics):
            car = CarTrack(f'Car {3 + k}', f'trajectory_car{3 + k}',
                           extra_colors[k % len(extra_colors)])
            self.cars.append(car)
            self.create_subscription(Odometry, topic,
                                     lambda msg, car=car: self.odom_cb(car, msg), 10)

        self.marker_pub = self.create_publisher(MarkerArray, '/lap_markers', 10)
        self.create_timer(0.1, self.publish_markers)

    # ------------------------------------------------------------------ map
    def map_cb(self, msg: OccupancyGrid):
        """Size the start line so it spans the track from wall to wall."""
        self.left_hw = self.raycast(msg, self.lat)
        self.right_hw = self.raycast(msg, (-self.lat[0], -self.lat[1]))
        self.get_logger().info(
            f'Start line spans {self.left_hw + self.right_hw:.2f} m across the track')

    def raycast(self, grid: OccupancyGrid, direction, max_range=10.0):
        info = grid.info
        res = info.resolution
        ox, oy = info.origin.position.x, info.origin.position.y
        d = 0.0
        while d < max_range:
            x = self.sx + d * direction[0]
            y = self.sy + d * direction[1]
            col = int((x - ox) / res)
            row = int((y - oy) / res)
            if not (0 <= col < info.width and 0 <= row < info.height):
                break
            val = grid.data[row * info.width + col]
            if val != 0:  # occupied or unknown -> wall
                break
            d += res / 2.0
        return max(d, 0.5)

    # ----------------------------------------------------------------- odom
    def odom_cb(self, car: CarTrack, msg: Odometry):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        now = self.get_clock().now()

        if car.prev_pos is None:
            car.prev_pos = (x, y)
            car.trajectory = [(x, y)]
            car.lap_start_time = now
            return

        px, py = car.prev_pos
        step = math.hypot(x - px, y - py)

        if step > self.reset_jump:
            # Car was teleported (e.g. /initialpose); start over
            self.get_logger().info(f'{car.name}: reset detected, clearing trajectory')
            car.trajectory = [(x, y)]
            car.dist_since_lap = 0.0
            car.lap_start_time = now
            car.prev_pos = (x, y)
            return

        car.dist_since_lap += step

        if self.crossed_start_line((px, py), (x, y)) and \
                car.dist_since_lap > self.min_lap_distance:
            car.lap += 1
            lap_time = (now - car.lap_start_time).nanoseconds * 1e-9
            self.get_logger().info(f'{car.name}: lap {car.lap} completed in {lap_time:.2f} s')
            car.trajectory = [(x, y)]
            car.dist_since_lap = 0.0
            car.lap_start_time = now
        else:
            lx, ly = car.trajectory[-1]
            if math.hypot(x - lx, y - ly) >= self.point_spacing:
                car.trajectory.append((x, y))

        car.prev_pos = (x, y)

    def local(self, p):
        dx, dy = p[0] - self.sx, p[1] - self.sy
        along = dx * self.fwd[0] + dy * self.fwd[1]
        side = dx * self.lat[0] + dy * self.lat[1]
        return along, side

    def crossed_start_line(self, p0, p1):
        a0, _ = self.local(p0)
        a1, s1 = self.local(p1)
        # Forward crossing only, and within the line's extent
        return a0 < 0.0 <= a1 and -self.right_hw <= s1 <= self.left_hw

    # -------------------------------------------------------------- markers
    def publish_markers(self):
        stamp = self.get_clock().now().to_msg()
        arr = MarkerArray()

        line = Marker()
        line.header.frame_id = self.frame_id
        line.header.stamp = stamp
        line.ns = 'start_line'
        line.id = 0
        line.type = Marker.LINE_STRIP
        line.action = Marker.ADD
        line.pose.orientation.w = 1.0
        line.scale.x = 0.15
        line.color.r, line.color.g, line.color.b, line.color.a = 0.0, 1.0, 0.0, 1.0
        line.points = [
            Point(x=self.sx - self.right_hw * self.lat[0],
                  y=self.sy - self.right_hw * self.lat[1], z=0.02),
            Point(x=self.sx + self.left_hw * self.lat[0],
                  y=self.sy + self.left_hw * self.lat[1], z=0.02),
        ]
        arr.markers.append(line)

        for i, car in enumerate(self.cars):
            traj = Marker()
            traj.header.frame_id = self.frame_id
            traj.header.stamp = stamp
            traj.ns = car.ns
            traj.id = 1 + i
            traj.pose.orientation.w = 1.0
            if len(car.trajectory) >= 2:
                traj.type = Marker.LINE_STRIP
                traj.action = Marker.ADD
                traj.scale.x = 0.08
                traj.color.r, traj.color.g, traj.color.b = car.color
                traj.color.a = 1.0
                traj.points = [Point(x=x, y=y, z=0.01 + 0.005 * i)
                               for x, y in car.trajectory]
            else:
                traj.action = Marker.DELETE
            arr.markers.append(traj)

        self.marker_pub.publish(arr)


def main(args=None):
    rclpy.init(args=args)
    node = LapVisualizer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
