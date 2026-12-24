# SPDX-FileCopyrightText: 2026 Yuzuki KUMITA
# SPDX-License-Identifier: BSD-3-Clause

import math
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Range
from std_msgs.msg import Float64
from std_srvs.srv import Trigger

from multi_sensor_kf.sensor_fusion_node import SensorFusionNode


def make_range_msg(value: float, min_r: float = 0.0, max_r: float = 10.0) -> Range:
    msg = Range()
    msg.min_range = min_r
    msg.max_range = max_r
    msg.range = value
    return msg


def spin_until_received(executor, target_lists, expected_len, timeout=2.0):
    start = time.time()
    while (
        any(len(lst) < expected_len for lst in target_lists)
        and (time.time() - start) < timeout
    ):
        executor.spin_once(timeout_sec=0.05)


def test_sensor_fusion_and_validation():
    rclpy.init()
    fusion_node = SensorFusionNode()
    test_node = Node('test_client_node')

    received_ranges = []
    received_vars = []

    sub_range = test_node.create_subscription(
        Range, 'fused/range', lambda msg: received_ranges.append(msg.range), 10
    )
    sub_var = test_node.create_subscription(
        Float64, 'fused/variance', lambda msg: received_vars.append(msg.data), 10
    )
    pub_a = test_node.create_publisher(Range, 'sensor_a/range', 10)
    pub_b = test_node.create_publisher(Range, 'sensor_b/range', 10)
    reset_cli = test_node.create_client(Trigger, 'reset_filter')

    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(fusion_node)
    executor.add_node(test_node)

    # DDSの接続（ディスカバリ）が完了するのを待つ
    for _ in range(10):
        executor.spin_once(timeout_sec=0.05)

    try:
        # 1. 正常なデータをセンサーAとBから送信して融合を確認
        pub_a.publish(make_range_msg(2.0))
        spin_until_received(executor, [received_ranges, received_vars], 1)
        assert len(received_ranges) == 1
        assert len(received_vars) == 1
        assert math.isclose(received_ranges[0], 2.0, rel_tol=1e-5)

        pub_b.publish(make_range_msg(3.0))
        spin_until_received(executor, [received_ranges, received_vars], 2)
        assert len(received_ranges) == 2
        assert len(received_vars) == 2
        # r_b (0.2) < r_a (1.0) なので 3.0 側に寄った値になるはず
        assert 2.5 < received_ranges[1] < 3.0
        assert received_vars[1] < received_vars[0]

        # 2. 不正な入力 (NaN, inf, 範囲外) が無視されることを確認
        pub_a.publish(make_range_msg(float('nan')))
        pub_b.publish(make_range_msg(float('inf')))
        pub_a.publish(make_range_msg(99.0, min_r=0.0, max_r=10.0))
        for _ in range(10):
            executor.spin_once(timeout_sec=0.02)
        assert len(received_ranges) == 2

        # 3. reset_filter サービスの動作確認
        assert reset_cli.wait_for_service(timeout_sec=2.0)
        future = reset_cli.call_async(Trigger.Request())
        start = time.time()
        while not future.done() and (time.time() - start) < 2.0:
            executor.spin_once(timeout_sec=0.05)
        assert future.done()
        assert future.result().success is True

        # リセット後は次の受信値で初期化されるはず
        pub_a.publish(make_range_msg(5.0))
        spin_until_received(executor, [received_ranges, received_vars], 3)
        assert len(received_ranges) == 3
        assert math.isclose(received_ranges[2], 5.0, rel_tol=1e-5)
    finally:
        test_node.destroy_subscription(sub_range)
        test_node.destroy_subscription(sub_var)
        executor.shutdown()
        test_node.destroy_node()
        fusion_node.destroy_node()
        rclpy.shutdown()
