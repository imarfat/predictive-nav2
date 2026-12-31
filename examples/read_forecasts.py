"""Print the endpoint of each track in the first nonempty forecast."""
import rclpy
from rclpy.time import Time

from predictive_nav_msgs.msg import ObstaclePredictionArray


def describe(message):
    origin = Time.from_msg(message.header.stamp)
    for obstacle in message.obstacles:
        if not obstacle.samples:
            continue
        end = obstacle.samples[-1]
        horizon = (Time.from_msg(end.stamp) - origin).nanoseconds / 1e9
        age = (origin - Time.from_msg(obstacle.last_observation)).nanoseconds / 1e9
        status = 'coasting' if obstacle.coasting else 'observed'
        yield (f'Obstacle {obstacle.id} ({status}, age {age:.2f} s) '
               f'at +{horizon:.2f} s in {message.header.frame_id} '
               f'({end.center.x:.2f}, {end.center.y:.2f}) m')


def main():
    rclpy.init()
    node = rclpy.create_node('read_forecasts')
    lines = []
    node.create_subscription(ObstaclePredictionArray, 'predicted_obstacles',
                             lambda message: lines.extend(describe(message)), 1)
    try:
        print('Waiting for a moving obstacle on predicted_obstacles...')
        while rclpy.ok() and not lines:
            rclpy.spin_once(node)
        for line in lines:
            print(line)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
