# Copyright 2026 Open Source Robotics Foundation, Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""ROS node for the lift manager."""

import sys

from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy
from rclpy.qos import HistoryPolicy
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from rmf_building_map_msgs.msg import Graph
from rmf_lift_msgs.msg import LiftRequest
from rmf_lift_msgs.msg import LiftSelectRequest
from rmf_lift_msgs.msg import LiftSelectResponse
from rmf_lift_msgs.msg import LiftState

from . import settings
from .lane_parsing import LaneMap
from .lift_manager_core import LiftManagerCore

# Same names as rmf_fleet_adapter/StandardNames.hpp
FINAL_LIFT_REQUEST_TOPIC = 'lift_requests'
ADAPTER_LIFT_REQUEST_TOPIC = 'adapter_lift_requests'
LIFT_STATE_TOPIC = 'lift_states'
# Lift selection (not in StandardNames.hpp); select requests come from the
# zone manager
ADAPTER_LIFT_SELECT_REQUEST_TOPIC = 'adapter_lift_select_requests'
LIFT_SELECT_REQUEST_TOPIC = 'lift_select_requests'
LIFT_SELECT_RESPONSE_TOPIC = 'lift_select_responses'
# Each fleet adapter's parsed graph (NavGraphTopicName in StandardNames.hpp)
NAV_GRAPH_TOPIC = 'nav_graphs'


class SettingsError(Exception):
    """The node's parameters are invalid at startup."""


class LiftManagerNode(Node):
    """Wire the lift manager core to its topics and parameters."""

    def __init__(self, **kwargs):
        super().__init__(
            'rmf_lift_manager',
            allow_undeclared_parameters=True,
            automatically_declare_parameters_from_overrides=True,
            **kwargs)

        for name, default in settings.DEFAULTS.items():
            if not self.has_parameter(name):
                self.declare_parameter(name, default)

        params = self._current_params()
        errors = settings.validate(params)
        if errors:
            raise SettingsError('; '.join(errors))

        # Same QoS as lift_supervisor (SystemDefaultsQoS().keep_last(10)):
        # reliability and durability are left to the middleware. On
        # CycloneDDS this resolves to reliable/volatile for both nodes.
        default_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.SYSTEM_DEFAULT,
            durability=DurabilityPolicy.SYSTEM_DEFAULT)
        transient_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=100,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL)
        # Select requests are read volatile: after a restart, old requests
        # are not received again (a relayed one could not be cancelled). The
        # zone manager repeats a request until lift_select_responses lists
        # its session, so one sent while we were down is not lost.
        select_request_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=100,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE)
        relay_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL)

        self._lift_request_pub = self.create_publisher(
            LiftRequest, FINAL_LIFT_REQUEST_TOPIC, transient_qos)
        self._lift_select_request_pub = self.create_publisher(
            LiftSelectRequest, LIFT_SELECT_REQUEST_TOPIC, relay_qos)
        # Latest full list only: late joiners get the current response.
        self._lift_select_response_pub = self.create_publisher(
            LiftSelectResponse, LIFT_SELECT_RESPONSE_TOPIC, relay_qos)

        # Same QoS as the fleet adapters' nav_graphs publisher
        # (rclcpp::QoS(10).transient_local()), so a graph published before
        # the lift manager started is still received.
        nav_graph_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL)

        logger = self.get_logger()
        self._lane_map = LaneMap(
            log_warn=logger.warning, log_error=logger.error)
        self._core = LiftManagerCore(
            publish=self._lift_request_pub.publish,
            publish_select=self._lift_select_request_pub.publish,
            publish_response=self._lift_select_response_pub.publish,
            now=lambda: self.get_clock().now().to_msg(),
            log_info=logger.info,
            log_warn=logger.warning,
            candidate_lifts=self._lane_map.candidate_lifts)
        self._core.set_settings(**settings.parse(params))

        # Parameter callbacks run in the same single-threaded executor and
        # default callback group as the subscriptions, so the core needs no
        # lock.
        self.add_on_set_parameters_callback(self._on_set_parameters)
        self.add_post_set_parameters_callback(self._post_set_parameters)

        self._adapter_lift_request_sub = self.create_subscription(
            LiftRequest, ADAPTER_LIFT_REQUEST_TOPIC,
            self._core.on_adapter_lift_request, transient_qos)
        self._lift_state_sub = self.create_subscription(
            LiftState, LIFT_STATE_TOPIC,
            self._core.on_lift_state, default_qos)
        self._adapter_lift_select_request_sub = self.create_subscription(
            LiftSelectRequest, ADAPTER_LIFT_SELECT_REQUEST_TOPIC,
            self._core.on_select_request, select_request_qos)
        self._nav_graph_sub = self.create_subscription(
            Graph, NAV_GRAPH_TOPIC, self._on_nav_graph, nav_graph_qos)

    def _on_nav_graph(self, graph):
        """Parse a fleet's nav graph and log its lift entries and groups."""
        logger = self.get_logger()
        try:
            entries = self._lane_map.update(graph)
        except Exception as e:  # noqa: B902 - a bad graph must not stop us
            # An exception escaping a callback would end rclpy.spin() and
            # leave every lift unmanaged. The fleet keeps its previous
            # entries and zone groups.
            logger.error(
                f'[{graph.name}] Could not parse nav graph, keeping the '
                f'previous one: {type(e).__name__}: {e}')
            return
        logger.info(
            f'[{graph.name}] Nav graph received: {len(entries)} lift entry '
            f'lanes')
        for e in entries:
            zone = f'zones {list(e.zones)}' if e.zones else 'no zone'
            logger.info(
                f'[{graph.name}] {e.floor} {e.lift}: lane {e.lane} from '
                f'{e.from_vertex or e.from_index}, {zone}')
        for group in self._lane_map.zone_groups(graph.name):
            zones = ', '.join(f'{floor} {list(names)}'
                              for floor, names in group.zones.items())
            logger.info(
                f'[{graph.name}] Zone group {list(group.lifts)}: {zones}')

    def _current_params(self):
        """Return all of the node's parameters as name -> value."""
        names = self.list_parameters([], 0).names
        return {name: self.get_parameter(name).value for name in names}

    def _on_set_parameters(self, params):
        """Refuse a parameter change that fails validation."""
        errors = settings.validate({p.name: p.value for p in params})
        if errors:
            return SetParametersResult(
                successful=False, reason='; '.join(errors))
        return SetParametersResult(successful=True)

    def _post_set_parameters(self, params):
        """Apply the parameters to the core after a change is accepted."""
        parsed = settings.parse(self._current_params())
        self._core.set_settings(**parsed)
        self.get_logger().info(f'Settings: {parsed}')


def main(args=None):
    """Run the lift manager node."""
    rclpy.init(args=args)
    try:
        node = LiftManagerNode()
    except SettingsError as e:
        rclpy.logging.get_logger('rmf_lift_manager').fatal(
            f'Invalid parameters: {e}')
        rclpy.try_shutdown()
        sys.exit(1)

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
