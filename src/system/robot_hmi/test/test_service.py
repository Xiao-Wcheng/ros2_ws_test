"""Exercise the user service shutdown path with no ROS, devices or sockets."""
from pathlib import Path
import sys
from unittest import TestCase
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import studio_bridge


class ExternalShutdownException(Exception):
    pass


class ServiceTest(TestCase):
    def run_service(self, failure):
        ros, node, server = Mock(), Mock(), Mock()
        ros.spin.side_effect = failure
        node_module = Mock(Node=Mock(return_value=node))
        executors = Mock(ExternalShutdownException=ExternalShutdownException)
        cache, listener = Mock(), Mock()
        modules = {'rclpy': ros, 'rclpy.node': node_module, 'rclpy.executors': executors}
        with patch.dict(sys.modules, modules), \
                patch.object(studio_bridge, 'ThreadingHTTPServer') as http, \
                patch.object(studio_bridge, 'subscribe', return_value=(cache, listener)):
            http.return_value.__enter__.return_value = server
            try:
                studio_bridge.main()
            finally:
                server.shutdown.assert_called_once()
                cache.devices.close.assert_called_once()
                listener.unregister.assert_called_once()
                node.destroy_node.assert_called_once()

    def test_external_shutdown_is_clean(self):
        self.run_service(ExternalShutdownException())

    def test_unexpected_failure_propagates_for_restart(self):
        with self.assertRaisesRegex(RuntimeError, 'unexpected'):
            self.run_service(RuntimeError('unexpected'))
