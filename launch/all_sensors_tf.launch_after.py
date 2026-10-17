from launch import LaunchDescription
from launch_ros.actions import Node

def make_tf(name, x, y, z, qx, qy, qz, qw, parent, child):
    return Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name=name,
        arguments=[
            '--x', str(x), '--y', str(y), '--z', str(z),
            '--qx', str(qx), '--qy', str(qy), '--qz', str(qz), '--qw', str(qw),
            '--frame-id', parent, '--child-frame-id', child,
        ],
    )

def generate_launch_description():
    return LaunchDescription([
        # --- LiDAR 1: چرخش و مبدأ اولیه، هر دو با flip ترکیب شده
        #     تا صحنه مثل یک جسم صلب بچرخد (t_new = Rx(180) * t_old) ---
	make_tf('tf_airy1', -0.3, 0.3, 0.320,
        -0.7028482, 0.0902500, 0.6991281, -0.0952846,     # ← پیچ ۲٫۵− درجه
        	'base_link', 'airy1_link'),
        # --- LiDAR 2: به همین ترتیب ---
	make_tf('tf_airy2', 0.56, 0.3, 1.830,
        0.9954303, 0.0, -0.0954910, 0.0,     # ← پیچ ۰٫۵− درجه
        	'base_link', 'airy2_link'),
	make_tf('tf_cam_mount', -0.3, 0.32, 0.160,
        	0.9975641, 0.0, -0.0697565, 0.0,     # ← ۱۸۰° X + پیچ ۵° (−۲° پادساعتگرد)
        	'base_link', 'camera_link'),
        # --- زنجیره داخلی دوربین ---
        make_tf('tf_depth', 0.0, 0.0, 0.0,
                0.0, 0.0, 0.0, 1.0,
                'camera_link', 'camera_depth_frame'),
        make_tf('tf_depth_optical', 0.0, 0.0, 0.0,
                0.5, -0.5, -0.5, 0.5,
                'camera_depth_frame', 'camera_depth_optical_frame'),
        make_tf('tf_color', -0.000518, 0.014770, 0.000056,
                -0.001395, -0.002190, -0.000610, 0.999996,
                'camera_link', 'camera_color_frame'),
        make_tf('tf_color_optical', 0.0, 0.0, 0.0,
                0.5, -0.5, -0.5, 0.5,
                'camera_color_frame', 'camera_color_optical_frame'),
    ])
