"""Pose trajectory validation and terminal velocity envelopes, no ROS nodes."""
import math
import numpy as np
import pytest
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Path


def trajectory(yaw_rate=.02, steps=20):
    path=Path();p=np.zeros(3)
    for i in range(steps+1):
        item=PoseStamped();item.pose.position.x=float(p[0]);item.pose.position.y=float(p[1])
        item.pose.orientation.z=math.sin(p[2]/2);item.pose.orientation.w=math.cos(p[2]/2)
        path.poses.append(item)
        p+=np.array([math.cos(p[2])*.01,math.sin(p[2])*.01,yaw_rate])*.1
    command=Twist();command.linear.x=.01;command.angular.z=yaw_rate
    return path,command


@pytest.mark.parametrize('steps', [1, 20, 40, 100])
def test_pose_prediction_validates_rotating_body_velocities(steps):
    from pose_mpc import validate_pose_prediction
    path,command=trajectory(steps=steps)
    yaw=validate_pose_prediction(path,command,(0.,0.,0.),steps)
    assert yaw[-1]==pytest.approx(.002*steps)
    path.poses.pop()
    with pytest.raises(ValueError, match='horizon'):
        validate_pose_prediction(path,command,(0.,0.,0.),steps)


@pytest.mark.parametrize('bad',['yaw_command','quaternion','angular_jump','xy_command','nan'])
def test_bad_pose_prediction_rejected(bad):
    from pose_mpc import validate_pose_prediction
    path,command=trajectory()
    if bad=='yaw_command':command.angular.z=.03
    elif bad=='quaternion':path.poses[2].pose.orientation.w=.5
    elif bad=='angular_jump':
        path.poses[2].pose.orientation.z=math.sin(.1)
        path.poses[2].pose.orientation.w=math.cos(.1)
    elif bad=='xy_command':command.linear.x=.02
    else:path.poses[2].pose.orientation.z=float('nan')
    with pytest.raises(ValueError):validate_pose_prediction(path,command,(0.,0.,0.))


def test_angular_cap_tapers_with_position_and_heading_without_stalling_rotation():
    from pose_mpc import limit_goal_yaw_rate
    far=limit_goal_yaw_rate(.15,(0.,0.,0.),(1.,0.),1.)
    near=limit_goal_yaw_rate(.15,(0.,0.,0.),(.05,0.),1.)
    at_goal=limit_goal_yaw_rate(.15,(0.,0.,0.),(0.,0.),1.)
    small_error=limit_goal_yaw_rate(.15,(0.,0.,0.),(1.,0.),.06)
    assert far==.15 and 0.<near<at_goal<far and small_error==pytest.approx(.072)
    assert limit_goal_yaw_rate(.1,(0.,0.,math.pi-.01),(0.,0.),-math.pi+.01)==0.


@pytest.mark.parametrize('sign', [-1., 1.])
def test_final_yaw_speed_doubles_only_after_position_arrival(sign):
    from pose_mpc import limit_goal_yaw_rate
    assert limit_goal_yaw_rate(sign*.15,(0.,0.,0.),(0.,0.),sign) == pytest.approx(sign*.09)
    assert limit_goal_yaw_rate(sign*.15,(0.,0.,0.),(.03,0.),sign) == pytest.approx(sign*.111)
    assert limit_goal_yaw_rate(sign*.15,(0.,0.,0.),(.06,0.),sign) == pytest.approx(sign*.066)
    # Do not amplify a solver command or defeat its acceleration ramp.
    assert limit_goal_yaw_rate(sign*.02,(0.,0.,0.),(0.,0.),sign) == pytest.approx(sign*.02)
    assert limit_goal_yaw_rate(sign*.1,(0.,0.,0.),(0.,0.),sign*.04) == 0.


@pytest.mark.parametrize('sign', [-1., 1.])
def test_prediction_accepts_new_angular_limit_and_rejects_overspeed(sign):
    from pose_mpc import validate_pose_prediction
    path, command = trajectory(sign*.15)
    validate_pose_prediction(path, command, (.01, 0., sign*.15))
    path, command = trajectory(sign*.16)
    with pytest.raises(ValueError):
        validate_pose_prediction(path, command, (.01, 0., sign*.15))
