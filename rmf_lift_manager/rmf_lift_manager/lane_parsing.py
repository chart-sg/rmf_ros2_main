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

"""
Find lift entry lanes, their waiting zones and zone groups from nav graphs.

From them, LaneMap gives the candidate lifts for a lift select request and
the lanes to close to steer a robot to one lift.

Each fleet adapter publishes its parsed graph on nav_graphs
(rmf_building_map_msgs/Graph, name = fleet name), built by
rmf_traffic_ros2::convert(). Edge i of that message is the fleet's lane i,
the index a LaneRequest closes.

Floors are the nav graph's level names (map_name), and a request's
origin_floor / next_floor are compared with them. They must therefore also
be the lift floor names in LiftState (true in chart_lab: L1, L2).

A lift's waiting zones on a floor are its immediate zones: tracing back
from its entry lane along that floor's lanes, the zones whose exit lane is
reached with no other zone in between. Distance doesn't matter, and a lift
may have several.
"""

from collections import deque
from collections import namedtuple

# One lane into a lift on one floor, in one fleet's graph.
#   lane: the fleet's lane index (edge index in its nav_graphs Graph).
#   from_vertex: name of the vertex the lane starts at ('' if unnamed).
#   from_index: index of that vertex.
#   zones: sorted tuple of the immediate zones on the same floor whose exit
#     leads to this lane with no other zone in between; () if none.
LiftEntry = namedtuple(
    'LiftEntry',
    ['fleet', 'floor', 'lift', 'lane', 'from_vertex', 'from_index',
     'zones'])

# Zones serving exactly the same lifts, across floors.
#   lifts: sorted tuple of lift names.
#   zones: floor -> sorted tuple of zone names.
ZoneGroup = namedtuple('ZoneGroup', ['lifts', 'zones'])

# convert() serializes both LiftSessionBegin and LiftSessionEnd as
# lift_end_*; only the entry_/exit_ prefix tells them apart. Upstream reads
# entry_lift_end_* back as LiftSessionBegin (convert_Graph.cpp). A lane into
# a lift carries it on entry only; a mock lift lane carries both.
_LIFT_BEGIN_LIFT = 'entry_lift_end_lift_name'
_LIFT_BEGIN_FLOOR = 'entry_lift_end_floor_name'
_LIFT_END_PREFIX = 'exit_lift_end_'
# Any lift event: session begin/end, door open, move between floors.
_LIFT_EVENT_PREFIXES = ('entry_lift_', 'exit_lift_')
_ZONE_EXIT = 'entry_ZonePreExit_zone_name'
_ZONE_ENTRY = 'entry_ZonePreEntry_zone_name'
_MAP_NAME = 'map_name'
# Bad lanes listed in the warning before '...'.
_BAD_LANES_SHOWN = 5


def fleet_of(session_id):
    """Return the fleet name: the part of session_id before '/'."""
    return session_id.split('/', 1)[0]


def _params(params):
    """Map Param messages by name."""
    return {p.name: p for p in params}


def _is_lift_edge(params):
    """Return whether a lane has any lift event (into, out of, in a lift)."""
    return any(name.startswith(_LIFT_EVENT_PREFIXES) for name in params)


class LaneMap:
    """Lift entry lanes and zone groups of every fleet's nav graph."""

    def __init__(self, log_warn, log_error):
        """
        Create an empty map.

        log_warn, log_error: callables (str), e.g. a ROS logger's warning
        and error.
        """
        self._log_warn = log_warn
        self._log_error = log_error
        # fleet -> list of LiftEntry
        self._entries = {}
        # fleet -> list of ZoneGroup
        self._groups = {}

    # ------------------------------------------------------------------
    # Public

    def update(self, graph):
        """
        Parse one fleet's nav graph, replacing its entries and zone groups.

        graph: rmf_building_map_msgs/Graph. Return the fleet's entries.
        """
        fleet = graph.name
        entries = self._parse(fleet, graph)
        groups = self._build_groups(entries)
        # Stored together only once both are built: if parsing or grouping
        # raises, the fleet keeps its previous entries and groups.
        self._entries[fleet] = entries
        self._groups[fleet] = groups
        return list(entries)

    def zone_groups(self, fleet):
        """Return the fleet's zone groups, sorted by their lifts."""
        return list(self._groups.get(fleet, []))

    def candidate_lifts(self, request):
        """
        Return the lifts that may serve request, to fill its chosen_lifts.

        The lifts of the requesting fleet's zone group that has
        request.zone_name on origin_floor, keeping those with an entry lane
        on next_floor (all of them when next_floor is empty). Sorted. []
        when zone_name is empty or not a group's zone on origin_floor, or
        the fleet's graph has not arrived; an error is logged then.

        request: LiftSelectRequest.
        """
        lifts = self._find_lifts(request)
        if not lifts:
            self._log_error(
                f'[{request.session_id}] No lift for zone '
                f'[{request.zone_name}] from [{request.origin_floor}] to '
                f'[{request.next_floor}] in the nav graph')
        return lifts

    def _find_lifts(self, request):
        """Return candidate_lifts(request) without logging."""
        if not request.zone_name:
            return []
        fleet = fleet_of(request.session_id)
        for group in self._groups.get(fleet, []):
            if request.zone_name not in group.zones.get(
                    request.origin_floor, ()):
                continue
            if not request.next_floor:
                return list(group.lifts)
            return [lift for lift in group.lifts
                    if self._lift_entries(fleet, request.next_floor, lift)]
        return []

    def lanes_to_close(self, fleet, floor, zone, lift):
        """
        Return the lane indices to close so a robot in zone goes to lift.

        The robot waits in zone on floor and has been given lift. The lanes
        are every entry lane on floor into the zone's other lifts (the lifts
        of its zone group, as candidate_lifts uses), including access lanes
        from other zones: the whole lift is closed for this robot. Sorted
        fleet lane indices, for LaneRequest.close_lanes; [] if the zone
        leads to lift alone.

        The closures are meant for this robot only (robot-specific lane
        closing is still to build; LaneRequest is fleet-wide for now).
        They stay until reopened: send the same list in
        LaneRequest.open_lanes once the robot has entered its lift or its
        select session ends.

        Raises ValueError if the fleet's graph hasn't arrived, zone isn't a
        waiting zone on floor, or lift isn't one of the zone's lifts.
        """
        if fleet not in self._groups:
            raise ValueError(f'no nav graph received for fleet [{fleet}]')
        lifts = next((g.lifts for g in self._groups[fleet]
                      if zone in g.zones.get(floor, ())), None)
        if lifts is None:
            raise ValueError(
                f'[{zone}] is not a waiting zone on [{floor}] for fleet '
                f'[{fleet}]')
        if lift not in lifts:
            raise ValueError(
                f"[{lift}] is not one of zone [{zone}]'s lifts "
                f'{list(lifts)}')
        return sorted(e.lane for e in self._lift_entries(fleet, floor)
                      if e.lift in lifts and e.lift != lift)

    # ------------------------------------------------------------------
    # Lookups

    def _lift_entries(self, fleet, floor=None, lift=None):
        """
        Return the fleet's lift entries, sorted by floor, lift and lane.

        A lift has one entry per access lane, so several per floor when it
        has several. floor / lift: only entries on that floor / into that
        lift.
        """
        return [e for e in self._entries.get(fleet, [])
                if (floor is None or e.floor == floor)
                and (lift is None or e.lift == lift)]

    # ------------------------------------------------------------------
    # Parsing

    def _parse(self, fleet, graph):
        """Return the LiftEntry of every lane into a lift in graph."""
        vertices = graph.vertices
        floors = []
        for vertex in vertices:
            map_name = _params(vertex.params).get(_MAP_NAME)
            floors.append(map_name.value_string if map_name else '')

        # Keep lane indices: a bad edge is kept as None, not removed.
        edges = []
        bad = []
        for lane, e in enumerate(graph.edges):
            if e.v1_idx >= len(vertices) or e.v2_idx >= len(vertices):
                bad.append(lane)
                edges.append(None)
                continue
            edges.append((e.v1_idx, e.v2_idx, _params(e.params)))
        if bad:
            # One warning per graph, however many lanes are bad.
            shown = ', '.join(str(lane) for lane in bad[:_BAD_LANES_SHOWN])
            more = ', ...' if len(bad) > _BAD_LANES_SHOWN else ''
            self._log_warn(
                f'[{fleet}] Nav graph has {len(bad)} lane(s) referring to a '
                f'vertex beyond its {len(vertices)} vertices; ignored: lanes '
                f'[{shown}{more}]')

        # Reversed same-floor lanes without lift events, to trace back from
        # a lift entry to the zones leading to it. Each keeps its zone
        # transition: ('exit', zone), ('entry', zone) or None.
        incoming = {}
        for v1, v2, params in filter(None, edges):
            if floors[v1] != floors[v2] or _is_lift_edge(params):
                continue
            transition = None
            if _ZONE_EXIT in params:
                transition = ('exit', params[_ZONE_EXIT].value_string)
            elif _ZONE_ENTRY in params:
                transition = ('entry', params[_ZONE_ENTRY].value_string)
            incoming.setdefault(v2, []).append((v1, transition))

        entries = []
        for lane, edge in enumerate(edges):
            if edge is None:
                continue
            v1, v2, params = edge
            lift = params.get(_LIFT_BEGIN_LIFT)
            if lift is None or any(
                    name.startswith(_LIFT_END_PREFIX) for name in params):
                continue
            floor_param = params.get(_LIFT_BEGIN_FLOOR)
            floor = floor_param.value_string if floor_param else floors[v1]
            zones = self._immediate_zones(v1, incoming)
            entries.append(LiftEntry(
                fleet=fleet,
                floor=floor,
                lift=lift.value_string,
                lane=lane,
                from_vertex=vertices[v1].name,
                from_index=v1,
                zones=zones))

        entries.sort(key=lambda e: (e.floor, e.lift, e.lane))
        return entries

    @staticmethod
    def _immediate_zones(start, incoming):
        """
        Trace back from start to the zones leading straight to it.

        Breadth-first, backwards along incoming lanes. Crossing a zone
        transition lane ends that path: an exit lane gives its zone, an
        entry lane gives none (that zone's interior is in between). Plain
        lanes are followed. incoming holds only same-floor lanes without
        lift events, so the trace never changes floor or passes through a
        lift.

        Return the sorted tuple of zones found (() if none).
        """
        zones = set()
        seen = {start}
        queue = deque([start])
        while queue:
            vertex = queue.popleft()
            for previous, transition in incoming.get(vertex, []):
                if transition is not None:
                    if transition[0] == 'exit':
                        zones.add(transition[1])
                    continue
                if previous not in seen:
                    seen.add(previous)
                    queue.append(previous)
        return tuple(sorted(zones))

    # ------------------------------------------------------------------
    # Zone groups

    @staticmethod
    def _build_groups(entries):
        """
        Group zones serving exactly the same lifts, across floors.

        A lift's zones on a floor are the immediate zones of all its access
        lanes there (a lift may have several). A zone serves the lifts on its
        floor that have it. Zones with equal lift sets share a group; a lift
        may be in several groups.
        """
        zone_lifts = {}
        for entry in entries:
            for zone in entry.zones:
                zone_lifts.setdefault((entry.floor, zone), set()).add(
                    entry.lift)

        groups = {}
        for (floor, zone), lifts in zone_lifts.items():
            groups.setdefault(tuple(sorted(lifts)), {}).setdefault(
                floor, set()).add(zone)
        return [ZoneGroup(lifts=lifts,
                          zones={floor: tuple(sorted(names))
                                 for floor, names in sorted(zones.items())})
                for lifts, zones in sorted(groups.items())]
