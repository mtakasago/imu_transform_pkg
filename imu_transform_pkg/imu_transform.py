#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from sensor_msgs.msg import Imu

class ImuCoordinateTransform(Node):
    def __init__(self):
        super().__init__('imu_coordinate_transform')

        # パラメータ宣言
        self.declare_parameter('input_topic', '/camera/camera/imu')
        self.declare_parameter('output_topic', '/imu_transformed')

        # パラメータ取得
        input_topic = self.get_parameter('input_topic').value
        output_topic = self.get_parameter('output_topic').value

        # QoSプロファイル設定（RealSense用）
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,  # ★BEST_EFFORTに変更★
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            durability=DurabilityPolicy.VOLATILE
        )

        # Subscriber & Publisher
        self.subscription = self.create_subscription(
            Imu,
            input_topic,
            self.imu_callback,
            qos_profile)  # ★QoSプロファイルを適用★

        # Publisherは通常のRELIABLEでOK
        self.publisher = self.create_publisher(
            Imu,
            output_topic,
            10)

        self.get_logger().info(f'IMU座標変換ノード起動')
        self.get_logger().info(f'入力: {input_topic} (QoS: BEST_EFFORT)')
        self.get_logger().info(f'出力: {output_topic}')
        self.get_logger().info(f'変換: vx=rz, vy=-rx, vz=-ry')

    def imu_callback(self, msg):
        # 新しいIMUメッセージを作成
        transformed_msg = Imu()

        # ヘッダーをコピー
        transformed_msg.header = msg.header

        # 線形加速度の座標変換
        # vx = rz, vy = -rx, vz = -ry
        rx = msg.linear_acceleration.x
        ry = msg.linear_acceleration.y
        rz = msg.linear_acceleration.z

        transformed_msg.linear_acceleration.x = rz
        transformed_msg.linear_acceleration.y = -rx
        transformed_msg.linear_acceleration.z = -ry

        # 角速度の座標変換
        # 同じ変換を適用
        gx = msg.angular_velocity.x
        gy = msg.angular_velocity.y
        gz = msg.angular_velocity.z

        transformed_msg.angular_velocity.x = gz
        transformed_msg.angular_velocity.y = -gx
        transformed_msg.angular_velocity.z = -gy

        # オリエンテーションはコピー（使用されない場合が多い）
        transformed_msg.orientation = msg.orientation

        # 共分散行列もコピー
        transformed_msg.linear_acceleration_covariance = msg.linear_acceleration_covariance
        transformed_msg.angular_velocity_covariance = msg.angular_velocity_covariance
        transformed_msg.orientation_covariance = msg.orientation_covariance

        # パブリッシュ
        self.publisher.publish(transformed_msg)

def main(args=None):
    rclpy.init(args=args)
    node = ImuCoordinateTransform()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
