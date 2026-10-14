"""Run with PYTHONPATH pointing to the team's py_bt_ros checkout."""
import asyncio
from concurrent.futures import Future
import importlib.util
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import MagicMock, patch

from modules.base_bt_nodes import Status

spec = importlib.util.spec_from_file_location(
    'role3_nodes', Path(__file__).parents[1] / 'scenarios/tb3_capture/bt_nodes.py')
nodes = importlib.util.module_from_spec(spec)
spec.loader.exec_module(nodes)


class Client:
    def __init__(self):
        self.ready = True
        self.calls = []

    def service_is_ready(self):
        return self.ready

    def call_async(self, request):
        future = Future()
        self.calls.append((request, future))
        return future


class CaptureImageTests(unittest.TestCase):
    def setUp(self):
        self.client = Client()
        node = MagicMock()
        node.create_client.return_value = self.client
        self.agent = SimpleNamespace(ros_bridge=SimpleNamespace(node=node))
        self.board = {}
        clock = patch.object(nodes.time, 'monotonic', return_value=0.0)
        self.clock = clock.start()
        self.addCleanup(clock.stop)
        self.leaf = nodes.CaptureImage('CaptureImage', self.agent)

    def tick(self):
        return asyncio.run(self.leaf.run(self.agent, self.board))

    def respond(self, success, message, index=0):
        self.client.calls[index][1].set_result(
            SimpleNamespace(success=success, message=message))

    def test_uses_capture_image_trigger_service(self):
        self.agent.ros_bridge.node.create_client.assert_called_once_with(
            nodes.Trigger, '/capture_image')

    def test_running_ticks_send_one_request(self):
        for _ in range(10):
            self.assertEqual(self.tick(), Status.RUNNING)
        self.assertEqual(len(self.client.calls), 1)

    def test_success(self):
        self.tick()
        self.respond(True, '/home/user/bt_captures/capture_20261014_160436.png')
        self.assertEqual(self.tick(), Status.SUCCESS)

    def test_server_reports_failure(self):
        self.tick()
        self.respond(False, 'no camera image yet')
        self.assertEqual(self.tick(), Status.FAILURE)

    def test_new_request_after_completion(self):
        self.tick()
        self.respond(True, 'first.png')
        self.tick()
        self.assertEqual(self.tick(), Status.RUNNING)
        self.assertEqual(len(self.client.calls), 2)

    def test_waits_for_server_then_times_out(self):
        self.client.ready = False
        self.assertEqual(self.tick(), Status.RUNNING)
        self.clock.return_value = 9.9
        self.assertEqual(self.tick(), Status.RUNNING)
        self.clock.return_value = 10.0
        self.assertEqual(self.tick(), Status.FAILURE)
        self.assertFalse(self.client.calls)

    def test_late_server_is_used(self):
        self.client.ready = False
        self.tick()
        self.clock.return_value = 5.0
        self.client.ready = True
        self.assertEqual(self.tick(), Status.RUNNING)
        self.assertEqual(len(self.client.calls), 1)

    def test_response_timeout(self):
        self.tick()
        self.clock.return_value = 5.0
        self.assertEqual(self.tick(), Status.FAILURE)

    def test_late_response_after_timeout_is_ignored(self):
        self.tick()
        self.clock.return_value = 5.0
        self.tick()
        self.respond(True, 'late.png')
        self.assertEqual(self.tick(), Status.RUNNING)
        self.assertEqual(len(self.client.calls), 2)

    def test_call_error(self):
        self.tick()
        self.client.calls[0][1].set_exception(RuntimeError('transport'))
        self.assertEqual(self.tick(), Status.FAILURE)

    def test_halt_resets_request(self):
        self.tick()
        self.leaf.halt()
        self.assertEqual(self.tick(), Status.RUNNING)
        self.assertEqual(len(self.client.calls), 2)


if __name__ == '__main__':
    unittest.main()
