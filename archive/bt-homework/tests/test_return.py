"""Run with PYTHONPATH pointing to the team's py_bt_ros checkout."""
import asyncio
from concurrent.futures import Future
import importlib.util
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import MagicMock, patch

from geometry_msgs.msg import PoseStamped
from modules.base_bt_nodes import Status

spec=importlib.util.spec_from_file_location('role2_nodes',Path(__file__).parents[1]/'scenarios/tb3_capture/bt_nodes.py')
nodes=importlib.util.module_from_spec(spec);spec.loader.exec_module(nodes)


def pose(x=1.0):
    p=PoseStamped();p.header.frame_id='map';p.pose.position.x=x;p.pose.orientation.w=1.0
    return p


class Handle:
    accepted=True
    def __init__(self): self.result=Future();self.cancels=0
    def get_result_async(self):return self.result
    def cancel_goal_async(self):
        self.cancels+=1;f=Future();f.set_result(SimpleNamespace(goals_canceling=[object()]));return f


class Client:
    def __init__(self):self.ready=True;self.sent=[]
    def server_is_ready(self):return self.ready
    def send_goal_async(self,goal):
        f=Future();self.sent.append((goal,f));return f


class ReturnTests(unittest.TestCase):
    def setUp(self):
        self.client=Client();self.agent=SimpleNamespace(ros_bridge=SimpleNamespace(node=MagicMock()))
        self.board={'home_pose':pose(-1.0),'goal_pose':pose(20.0)}
        patcher=patch('modules.base_bt_nodes_ros.ActionClient',return_value=self.client)
        patcher.start();self.addCleanup(patcher.stop)
        clock=patch.object(nodes.time,'monotonic',return_value=0.0)
        self.clock=clock.start();self.addCleanup(clock.stop)
        self.leaf=nodes.Return('Return',self.agent)
    def tick(self):return asyncio.run(self.leaf.run(self.agent,self.board))
    def accept(self,index=0):
        h=Handle();self.client.sent[index][1].set_result(h);return h
    def test_home_pose_used_and_blackboard_not_modified(self):
        original=self.board['home_pose'];self.assertEqual(self.tick(),Status.RUNNING)
        request=self.client.sent[0][0]
        self.assertEqual(request.pose.pose.position.x,-1.0)
        self.assertIs(self.board['home_pose'],original)
        self.assertIsNot(request.pose,original)
        self.assertEqual(request.pose.header.stamp.sec,0)
    def test_running_ticks_send_one_goal(self):
        for _ in range(10):self.assertEqual(self.tick(),Status.RUNNING)
        self.assertEqual(len(self.client.sent),1)
    def test_success(self):
        self.tick();h=self.accept();h.result.set_result(SimpleNamespace(status=4))
        self.assertEqual(self.tick(),Status.SUCCESS);self.assertEqual(self.board['return_result'],'succeeded')
        self.leaf.halt();self.assertEqual(h.cancels,0)
    def test_failure_aborted(self):
        self.tick();h=self.accept();h.result.set_result(SimpleNamespace(status=6))
        self.assertEqual(self.tick(),Status.FAILURE);self.assertEqual(self.board['return_result'],'aborted')
    def test_failure_canceled(self):
        self.tick();h=self.accept();h.result.set_result(SimpleNamespace(status=5))
        self.assertEqual(self.tick(),Status.FAILURE);self.assertEqual(self.board['return_result'],'canceled')
    def test_rejection_does_not_retry_forever(self):
        self.tick();self.client.sent[0][1].set_result(SimpleNamespace(accepted=False))
        for _ in range(3):self.assertEqual(self.tick(),Status.FAILURE)
        self.assertEqual(len(self.client.sent),1)
    def test_missing_home(self):
        del self.board['home_pose'];self.assertEqual(self.tick(),Status.FAILURE)
        self.assertFalse(self.client.sent)
    def test_invalid_home(self):
        for bad in [PoseStamped(),None,'bad']:
            self.leaf.halt();self.board['home_pose']=bad
            self.assertEqual(self.tick(),Status.FAILURE)
        self.assertFalse(self.client.sent)
    def test_nan_home(self):
        self.board['home_pose'].pose.position.x=float('nan')
        self.assertEqual(self.tick(),Status.FAILURE)
    def test_server_timeout(self):
        self.client.ready=False;self.assertEqual(self.tick(),Status.RUNNING)
        self.clock.return_value=11;self.assertEqual(self.tick(),Status.FAILURE)
    def test_response_error(self):
        self.tick();self.client.sent[0][1].set_exception(RuntimeError('transport'))
        self.assertEqual(self.tick(),Status.FAILURE)
    def test_result_error(self):
        self.tick();h=self.accept();h.result.set_exception(RuntimeError('result'))
        self.assertEqual(self.tick(),Status.FAILURE)
    def test_halt_before_acceptance_cancels_late_goal(self):
        self.tick();self.leaf.halt();h=self.accept();self.assertEqual(h.cancels,1)
        h.result.set_result(SimpleNamespace(status=5));self.assertFalse(self.leaf.pending_navigation)
    def test_halt_after_acceptance(self):
        self.tick();h=self.accept();self.leaf.halt();self.assertEqual(h.cancels,1)
        self.assertTrue(self.leaf.pending_navigation)
    def test_response_timeout(self):
        self.tick();self.clock.return_value=11;self.assertEqual(self.tick(),Status.FAILURE)
        self.leaf.halt();h=self.accept();self.assertEqual(h.cancels,1)
    def test_navigation_timeout(self):
        self.tick();h=self.accept();self.clock.return_value=181
        self.assertEqual(self.tick(),Status.FAILURE);self.assertEqual(h.cancels,1)
    def test_restart_waits_for_old_goal(self):
        self.tick();h=self.accept();self.leaf.halt();self.tick()
        self.assertEqual(len(self.client.sent),1)
        h.result.set_result(SimpleNamespace(status=5));self.tick()
        self.assertEqual(len(self.client.sent),2)
    def test_result_can_arrive_immediately(self):
        handle=Handle();handle.result.set_result(SimpleNamespace(status=4))
        def instant(goal):
            f=Future();f.set_result(handle);return f
        self.client.send_goal_async=instant
        self.assertEqual(self.tick(),Status.SUCCESS)


if __name__=='__main__':unittest.main()
