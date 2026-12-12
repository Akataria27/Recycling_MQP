import rclpy
import pymoveit2
from math import cos, sin
from rclpy.node import Node
from math import pi
from franka_msgs.srv import ErrorRecovery
from time import sleep  

class PandaGraspExecutor(Node):
    def __init__(self):
        super().__init__('panda_grasp_executor')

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

        self.moveit2_servo = pymoveit2.MoveIt2Servo(
            node=self,
            frame_id='panda_link0',
            callback_group=rclpy.callback_groups.ReentrantCallbackGroup()
        )
        sleep(5) # wait for config and rvizzy to fully load
        self.get_logger().info('Servo Initialized')

        plan = self.moveit2.plan(
            position=[0.40, 0.1, 0.35],
            quat_xyzw=[0.926, 0.378, 0.002, 0.001],
            frame_id="panda_link0",
            cartesian=True)
        self.moveit2.execute(plan)
        self.moveit2.wait_until_executed()

        self.create_timer(0.01, self.servo_motion)
        self.go_right = False
    
    def servo_motion(self):
        if self.moveit2.joint_state is None: # lowkey might not need this i am sleeping for long enough in init
            return
        posed_stamped = self.moveit2.compute_fk(fk_link_names=['panda_link7'])
        panda_link_y = posed_stamped[0].pose.position.y
        # i dont really know what panda link 7 really is to be honest, specifically what the x y z refers to with respect to panda link 7 !!!!!! 
        # i need someone genius to check

        print(panda_link_y)

        if panda_link_y < -0.2 and not self.go_right:
            self.go_right = True
            sleep(.25)

        if self.go_right:
            self.moveit2_servo.servo(
                linear=(0.0, 0.1, 0.0), # in m/s ????
                angular=(0.0, 0.0, 0.0)
            )

            if panda_link_y > 0.4:
                self.go_right = False
                sleep(.25)

        elif not self.go_right:
            self.moveit2_servo.servo(
                linear=(0.0, -0.1, 0.0), # in m/s ????
                angular=(0.0, 0.0, 0.0)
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