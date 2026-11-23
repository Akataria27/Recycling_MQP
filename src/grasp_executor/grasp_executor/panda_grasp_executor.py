import rclpy
import pymoveit2
import panda_py
from rclpy.node import Node
from grasp_interfaces.msg import GraspCandidate
from std_msgs.msg import String, Header
from franka_msgs.msg import FrankaState
from math import pi
from scipy.spatial.transform import Rotation
from franka_msgs.srv import ErrorRecovery
from time import sleep
from grasp_interfaces.msg import GraspCandidate, TrackedObject, TrackedObjectArray
from geometry_msgs.msg import Quaternion
from rclpy.time import Time

Z_drop = 0.18 #0.185 is good
Z_lift = 0.2 #0.25
CONVEYOR_SPEED = 0.0785398163397

def final_angle(angle):
    a = angle - pi/2                 
    return (a + pi/2) % pi - pi/2    

class PandaGraspExecutor(Node):
    def __init__(self):
        super().__init__('panda_grasp_executor')

        # Declare States
        self.collide = False
        self.state = "runnin"

        # subscribe to my youtube channel
        self.state_sub = self.create_subscription(FrankaState,'/franka_robot_state_broadcaster/robot_state', self.franka_state_callback, 1, callback_group=rclpy.callback_groups.ReentrantCallbackGroup())
        self.sub2 = self.create_subscription(TrackedObject, '/franka/target', self.tracked_object_callback, 1)

        # Publishers
        self.send_state = self.create_publisher(String, '/state', 1)

        # Client
        self.recover = self.create_client(ErrorRecovery, '/error_recovery_service_server/error_recovery')

        # PyMoveit2
        self.moveit2 = pymoveit2.MoveIt2(
            node = self,
            joint_names = ["panda_joint1","panda_joint2","panda_joint3","panda_joint4","panda_joint5","panda_joint6","panda_joint7"],
            base_link_name = "panda_link0",
            end_effector_name = "panda_link8",
            group_name = "panda_arm", 
            callback_group=rclpy.callback_groups.ReentrantCallbackGroup()
        )

        self.moveit2_grab = pymoveit2.GripperInterface(
            node= self,
            gripper_joint_names = ['panda_finger_joint1'],
            open_gripper_joint_positions = [0.035],
            closed_gripper_joint_positions = [0.0],
            gripper_group_name= 'hand',
            #use_move_group_action=True,
            # skip_planning=True,
            # skip_planning_fixed_motion_duration=0.1,
            max_effort= 100.0,
            callback_group=rclpy.callback_groups.MutuallyExclusiveCallbackGroup()
        )

        self.moveit2_grab.max_velocity = 0.1
        self.moveit2_grab.max_acceleration = 0.1

        # David (don't delete)
        # this only affects move to config????
        # self.moveit2.max_velocity = 0.1
        # self.moveit2.max_acceleration = 0.1
        
        self.get_logger().info('Panda Grasp Executor Initialized')
        #self.timer = self.create_timer(5.0, self.test)
    def test(self):
        self.moveit2_grab.close()
        self.moveit2_grab.wait_until_executed()
        self.moveit2_grab.open()
        self.moveit2_grab.wait_until_executed()
        print('hi')

# Ghost of collision past
        # self.moveit2.add_collision_box(
        #     id="conveyor",
        #     size=(2.0, 3.0, 0.02),             # x length, y thickness, z height
        #     position=(0.3, 0.0, -0.022), # center offset by half thickness
        #     quat_xyzw=(0.0, 0.0, 0.0, 1.0),    # no rotation
        #     frame_id="panda_link0")

            
    # Reflex Behaviour
    def franka_state_callback(self, msg):
        if self.collide:
            if msg.robot_mode == 4:
                req = ErrorRecovery.Request()
                future = self.recover.call_async(req)
                # spin_until_future_complete breaks nodes 
                print(future.result()) # this will probably not print success because reentrant group
                if future:
                    self._logger.warn('Successfully Performed Recovery Service... Now Waiting for next Goal')
                return

        elif msg.robot_mode == 4: # if not self.collide and msg.robot_mode == 4:
            self.state = 'not runnin'
            self.send_state.publish(String(data=self.state))
            self.get_logger().fatal('Reflex Detected. Aborting Movement...')
            self.moveit2.cancel_execution() # COULD BE REDUNDANT, DO GOALS GET REMOVED WHEN REFLEX STATE?
            self.collide = True

    def franka_recover(self):
        if self.collide:
            self.get_logger().info("Returning to Ready State...")
            self.ready_state()
            self.moveit2.wait_until_executed()
            sleep(1)
            self.collide = False
            self.get_logger().info("Successfully Returned to Ready State...")
            return True
        return False

    def tracked_object_callback(self, msg):
        self.state = 'runnin'
        self.send_state.publish(String(data=self.state))
        print(msg)

        X_TRANSLATION = 0.37
        Y_TRANSLATION = 0.77
        Z_TRANSLATION = 0.81

        # The obstacle node stores RealSense (x, y, z) as position (z, y, x)
        cam_z = msg.position.z
        cam_y = msg.position.y
        cam_x = msg.position.x

        dt = 3.35+ (self.get_clock().now() - Time.from_msg(msg.header.stamp)).nanoseconds * 1e-9 
        if cam_z < 0.01:
             cam_z = 0.01
        candidate = TrackedObject()
        candidate.header = msg.header
        candidate.position.x = (cam_x + X_TRANSLATION) + 0.05
        candidate.position.y = -cam_y + Y_TRANSLATION - 0.01 - dt * CONVEYOR_SPEED


        candidate.position.z = Z_TRANSLATION - cam_z + 0.28
        candidate.angle = final_angle(float(msg.angle))
        candidate.obj_class = int(msg.obj_class)

        self.callback(candidate)
        self.state = 'not_runnin'
        self.send_state.publish(String(data=self.state))

    # Main Callback
    def callback(self, object):
        self.get_logger().info("Candidate received!")
        self.send_state.publish(String(data=self.state))
        self.get_logger().info(f'angle: {object.angle} \n type: {object.obj_class}')
        Quaternion(x=0.926, y=-0.378, z=-0.002, w=-0.001)
        # 0. Multiply 2 Quaternions
        q_ref = Rotation.from_quat([0.926, 0.378, 0.002, 0.001])
        q_future = Rotation.from_euler('z', final_angle(object.angle))
        q = q_ref * q_future
        q = q.as_quat()

        # 1. Attack
        self.get_logger().info(f"1. Hover Above Object")
        self.moveit2.move_to_pose(
            position=[object.position.x, object.position.y, object.position.z - Z_drop],
            quat_xyzw=q,
            frame_id="panda_link0",
            cartesian=True
        )
        self.moveit2.wait_until_executed()

        # 1. Hover
        # self.moveit2.move_to_pose(
        #     position=[object.position.x, object.position.y, object.po
        #     sition.z],
        #     quat_xyzw=q,
        #     frame_id="panda_link0",
        #     cartesian=True
        # )
        # self.moveit2.wait_until_executed()
        self.get_logger().info("3. Closing Gripper...")
        
    
        # 2.5. Check for Collision (David patent)
        if self.franka_recover():
            return
        
        # 3. Gripper Close
        # self.moveit2_grab.close()
        # self.moveit2_grab.wait_until_executed()
        # panda_py.libfranka.Gripper('172.16.0.2').move(width=0.0, speed=1.0)
        panda_py.libfranka.Gripper('172.16.0.2').grasp(width=0.01, speed=1.0, force=40, epsilon_inner=0.1, epsilon_outer=1.0)
             

        # 4. Lift
        object.position.z += Z_lift 
        self.moveit2.move_to_pose(
                    position=[object.position.x, object.position.y, object.position.z],
                    quat_xyzw=q,
                    frame_id="panda_link0",
                    cartesian=True
                )
        self.moveit2.wait_until_executed()

        # 5. Move to Bin (Very Stupid Right Now)

        print(f'object type: {object.obj_class}')
 
        # 0 - Glass
        # 1 - Metal
        # 2 - Paper
        # 3 - Cardboard
        # 4 - Plastic
        if object.obj_class == 4:
             self.Plastic()
             self.moveit2.wait_until_executed()
        elif object.obj_class == 3 or object.obj_class == 2:
             self.Caper()
             self.moveit2.wait_until_executed()
        elif object.obj_class == 1:
             self.Plastic()
             self.moveit2.wait_until_executed()
        else:
             self.get_logger().info("unknown object type")
             pass
             


        # 6. Gripper Open
        self.get_logger().info("6. Unlocking Gripper...")
        # self.moveit2_grab.open()
        # self.moveit2_grab.wait_until_executed()
        panda_py.libfranka.Gripper('172.16.0.2').move(0.08, 1.0)

        # 7. Return to Ready
        self.ready_state()
        self.moveit2.wait_until_executed()

        self.get_logger().info("Grasp Completed")


    def ready_state(self):
        ready_joints = [
            0.0,          # panda_joint1
            -0.785398163, # panda_joint2
            0.0,          # panda_joint3
            -2.356194490, # panda_joint4
            0.0,          # panda_joint5
            1.570796327,  # panda_joint6
            0.785398163   # panda_joint7
        ]
        self.moveit2.move_to_configuration(
            joint_positions = ready_joints,
            joint_names = None,
            tolerance = 0.001,
            weight = 1.0
        )
    def Metal(self):
            ready_joints = [
                1.6744839862436145,
                -0.6691055855595387,
                0.05175189642495297,
                -2.6052077203826345,
                0.05460218845903496,
                1.919900497489505,
                -2.3919730606942053
            ]
            self.moveit2.move_to_configuration(
                joint_positions = ready_joints,
                joint_names = None,
                tolerance = 0.001,
                weight = 1.0
            )
    def Plastic(self):
            ready_joints = [
                1.9240846014399775,
                -0.18375854149408508,
                0.4613042202671407,
                -2.175517952467266,
                0.12252250736106798,
                2.0054316797786282,
                -2.020721671417954
            ]
            self.moveit2.move_to_configuration(
                joint_positions = ready_joints,
                joint_names = None,
                tolerance = 0.001,
                weight = 1.0
            )
    def Caper(self):
            ready_joints = [
            2.2932949163807113,
            -0.22034532675841642,
            2.326563802907328,
            -1.7181121883726957,
            0.16168630704614848,
            1.8674725285106235,
            0.5893037061658171
            ]
            self.moveit2.move_to_configuration(
                joint_positions = ready_joints,
                joint_names = None,
                tolerance = 0.001,
                weight = 1.0
            )
def main():
    rclpy.init()
    node = PandaGraspExecutor()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()