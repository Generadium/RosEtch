"""Run manually with a display and the built workspace sourced; no Pi required."""
import os
import json
import pathlib
import signal
import subprocess
import tempfile
import time

from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.qos import DurabilityPolicy, HistoryPolicy, ReliabilityPolicy


def main():
    package = pathlib.Path(get_package_share_directory('rosetch_rviz'))
    rviz_config = package / 'config/rosetch.rviz'
    assert rviz_config.is_file(), 'Missing installed RViz configuration: ' + str(rviz_config)
    domain = 200 + os.getpid() % 30
    configuration = json.loads((package / 'config/deployment.example.json').read_text())
    configuration['ros_domain_id'] = domain
    config_file = tempfile.NamedTemporaryFile(mode='w', suffix='.json')
    json.dump(configuration, config_file)
    config_file.flush()
    os.environ['ROSETCH_CONFIG'] = config_file.name
    os.environ['ROS_DOMAIN_ID'] = str(domain)
    rclpy.init()
    node = rclpy.create_node('rosetch_plugin_smoke')
    with tempfile.TemporaryFile(mode='w+') as log:
        process = subprocess.Popen(['rviz2', '-d', str(rviz_config)],
                                   stdout=log, stderr=subprocess.STDOUT)
        try:
            deadline = time.monotonic() + 20
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.1)
                if process.poll() is not None:
                    break
                subscribers = node.get_subscriptions_info_by_topic('/rosetch/route')
                if subscribers and 'rosetch_client' in node.get_node_names():
                    break
            assert process.poll() is None, 'RViz exited early'
            assert node.get_node_names().count('rosetch_client') == 1, 'Plugins must share one client'
            for topic in ['/map', '/rosetch/route']:
                endpoints = [e for e in node.get_subscriptions_info_by_topic(topic)
                             if e.node_name != 'rosetch_client']
                assert endpoints, 'Missing RViz display subscription: ' + topic
                for endpoint in endpoints:
                    assert endpoint.qos_profile.reliability == ReliabilityPolicy.RELIABLE
                    assert endpoint.qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL
                    # Some RMWs cannot discover remote history/depth and report UNKNOWN/0.
                    assert endpoint.qos_profile.history in (HistoryPolicy.KEEP_LAST,
                                                            HistoryPolicy.UNKNOWN)
                    if endpoint.qos_profile.history == HistoryPolicy.KEEP_LAST:
                        assert endpoint.qos_profile.depth == 1
            assert node.get_subscriptions_info_by_topic('/amcl_pose'), 'Missing position display'
        finally:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                try:
                    process.wait(timeout=25)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()
            log.seek(0)
            output = log.read()
            print(output)
            node.destroy_node()
            rclpy.shutdown()
        assert process.returncode == 0, 'RViz failed to shut down cleanly'
        assert 'could not be loaded' not in output.lower(), 'Plugin load failure'
    print('RViz plugins, shared runtime, display subscriptions, and shutdown passed')


if __name__ == '__main__':
    main()
