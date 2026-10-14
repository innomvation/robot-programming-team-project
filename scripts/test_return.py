#!/usr/bin/env python3
"""Manual home_pose test; py_bt_ros must be on PYTHONPATH, Nav2 active."""
import argparse
import asyncio
import importlib.util
import json
import math
from pathlib import Path
import time
from types import SimpleNamespace

import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import PoseStamped
from modules.base_bt_nodes import Status

spec=importlib.util.spec_from_file_location('role2_nodes',Path(__file__).parents[1]/'scenarios/tb3_capture/bt_nodes.py')
nodes=importlib.util.module_from_spec(spec);spec.loader.exec_module(nodes)


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--home',nargs=3,type=float,required=True,metavar=('X','Y','YAW'))
    parser.add_argument('--timeout',type=float,default=180)
    parser.add_argument('--use-sim-time',action='store_true')
    parser.add_argument('--output',default='/tmp/return-test.json')
    args=parser.parse_args()
    if not all(math.isfinite(n) for n in args.home) or not math.isfinite(args.timeout) or args.timeout<=0:
        parser.error('home must be finite and timeout must be positive')
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node=Node('role2_return_test')
    node.set_parameters([rclpy.parameter.Parameter('use_sim_time',value=args.use_sim_time)])
    agent=SimpleNamespace(ros_bridge=SimpleNamespace(node=node))
    pose=PoseStamped();pose.header.frame_id='map'
    pose.pose.position.x=args.home[0];pose.pose.position.y=args.home[1]
    pose.pose.orientation.z=math.sin(args.home[2]/2);pose.pose.orientation.w=math.cos(args.home[2]/2)
    board={'home_pose':pose};leaf=nodes.Return('Return',agent);leaf.navigation_timeout=args.timeout
    report={'home':args.home,'status':'INTERRUPTED'}
    async def loop():
        last=None
        while rclpy.ok():
            rclpy.spin_once(node,timeout_sec=.05)
            status=await leaf.run(agent,board)
            if status != last:print('BT status:',status.name,flush=True);last=status
            if status != Status.RUNNING:return status
    try:
        report['status']=asyncio.run(loop()).name
        report['return_result']=board.get('return_result')
        report['message']=board.get('return_error')
    except KeyboardInterrupt:
        pass
    finally:
        leaf.halt();deadline=time.monotonic()+10
        while rclpy.ok() and leaf.pending_navigation and time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=.1)
        report['cancellation_drained']=not leaf.pending_navigation
        Path(args.output).write_text(json.dumps(report,indent=2,ensure_ascii=False))
        node.destroy_node();rclpy.shutdown()
    print(json.dumps(report,ensure_ascii=False),flush=True)
    return 0 if report['status']=='SUCCESS' and report['cancellation_drained'] else 1


if __name__=='__main__':raise SystemExit(main())
