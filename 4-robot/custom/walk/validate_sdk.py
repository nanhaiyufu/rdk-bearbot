"""Check installed SDK types without initializing ROS or sending commands."""
import os
from pathlib import Path
import sys
sdk=Path(os.environ.get('Q1_SDK_ROOT','/home/sunrise/doc/4-robot/q1-sdk-v1.1.8.0'))
sys.path.insert(0,str(sdk/'examples/python'))
from rclpy.signals import SignalHandlerOptions
from aimdk_msgs.msg import McInputAction, McActionStatus, CommonState, McLocomotionVelocity
from aimdk_msgs.srv import GetMcAction, GetCurrentInputSource, SetMcInputSource
from common.mc_action_switcher import McActionSwitcher, McActionSwitchOptions
assert McInputAction.INPUTACTION_ADD==1001
assert McInputAction.INPUTACTION_DELETE==1003
assert CommonState.SUCCESS==1
assert hasattr(SignalHandlerOptions,'NO')
msg=McLocomotionVelocity()
for field in ['header','source','forward_velocity','lateral_velocity','angular_velocity','pitch_velocity','level']:
    assert hasattr(msg,field),field
assert hasattr(SetMcInputSource.Response().response.state,'reason')
assert hasattr(GetCurrentInputSource.Response().input_source,'name')
assert hasattr(GetMcAction.Response().info,'action_desc')
print('SDK_TYPES_OK; McActionStatus.RUNNING='+str(McActionStatus.RUNNING)+'; ROS not initialized; no commands sent')
