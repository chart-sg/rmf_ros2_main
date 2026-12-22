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

"""Lift manager logic, kept free of ROS node code so it can be tested."""

from collections import deque
import copy

from rmf_lift_msgs.msg import LiftRequest
from rmf_lift_msgs.msg import LiftSelectRequest
from rmf_lift_msgs.msg import LiftSelectResponse
from rmf_lift_msgs.msg import LiftSelectState

from .internal_selection import select_lift as default_internal_select
from .lane_parsing import fleet_of

ORDERING_FIFO = 'fifo'
ORDERING_PRIORITY = 'priority'
SELECTION_EXTERNAL = 'external'
SELECTION_INTERNAL = 'internal'

_SELECT_TYPES = (
    LiftSelectRequest.REQUEST_AGV_MODE,
    LiftSelectRequest.REQUEST_HUMAN_MODE,
)


def no_candidate_lifts(request):
    """
    Return no lifts: the default when no lane parser is given.

    Every select request is then dropped. The node passes
    LaneMap.candidate_lifts instead.
    """
    return []


class _SelectSession:
    """
    One lift trip asked for with a LiftSelectRequest.

    Kept from arrival until the robot's lift END_SESSION for its selected
    lift (a select end only while queued) or until it is dropped, including
    after the robot has entered its lift.
    """

    def __init__(self, request, seq):
        # The request; once relayed, chosen_lifts holds the relayed lifts.
        self.request = request
        # Arrival order, used for fifo and to break priority ties.
        self.seq = seq
        # Relayed to the lift group adapter (being selected or holding a lift).
        self.started = False
        # The selected lift, once a LiftState shows the session on it.
        self.lift = None
        # The robot asked its selected lift for next_floor.
        self.entered = False
        # A resend after entering has been warned about once.
        self.warned_resend = False


class _DirectSession:
    """
    A lift session started by a LiftRequest with no select request.

    Kept until the robot sends END_SESSION.
    """

    def __init__(self, first_floor):
        # destination_floor of the session's first LiftRequest.
        self.first_floor = first_floor
        # A later LiftRequest asked for a different floor.
        self.entered = False


class LiftManagerCore:
    """
    Serve lift selections one at a time and supervise lift requests.

    Lift requests: port of rmf_fleet_adapter's lift_supervisor, holding at
    most one active request per lift. A lift is not released while it is
    held for a select session.

    Lift selection: one current request at a time, either a select session
    or a direct session (a LiftRequest with no select request before it).
    The next selection is relayed to the lift group adapter only once the
    current robot has entered its lift or its session has ended. A select
    request is dropped on arrival if its next_floor is empty or equals its
    origin_floor, or if a lift still shows its session; and when its turn
    comes if no lift can be put in chosen_lifts. While the served select
    request has no lift, it is relayed again on each LiftState of its first
    chosen lift, so a reservation the lift group adapter lost is retried.

    Responses: after each message or settings change, a LiftSelectResponse
    listing the select session being served, then the waiting ones, is
    published if the list changed (always, after a drop).
    """

    def __init__(self, publish, publish_select, publish_response, now,
                 log_info, log_warn,
                 candidate_lifts=no_candidate_lifts,
                 internal_select=default_internal_select):
        """
        Create the core.

        publish: callable taking a LiftRequest, sends it on lift_requests.
        publish_select: callable taking a LiftSelectRequest, relays it to
            the lift group adapter on lift_select_requests. Only select
            requests are relayed, never ends.
        publish_response: callable taking a LiftSelectResponse, sends it
            on lift_select_responses.
        now: callable returning a builtin_interfaces/Time.
        log_info, log_warn: callables taking a string.
        candidate_lifts: callable (request) -> list of lift names parsed
            from lanes (lane_parsing.LaneMap.candidate_lifts). Fills an
            empty chosen_lifts; every lift the zone manager names must be
            among them.
        internal_select: callable (request, lifts) -> lift name or None.
            With selection_method internal and two or more lifts, it
            chooses the one lift put in chosen_lifts before the relay.
        """
        self._publish = publish
        self._publish_select = publish_select
        self._publish_response = publish_response
        self._now = now
        self._log_info = log_info
        self._log_warn = log_warn
        self._candidate_lifts = candidate_lifts
        self._internal_select = internal_select

        # lift_name -> active LiftRequest (supervisor)
        self._active_sessions = {}
        # lift_name -> session_id its latest LiftState shows ('' if none).
        # Only used to refuse a new select request from a session a lift
        # still shows; candidate lifts never come from lift states.
        self._lift_sessions = {}

        # session_id -> _SelectSession (queued or started)
        self._select = {}
        # session_ids of select sessions waiting for the slot
        self._queue = []
        # Last arrival number given to a select session.
        self._seq = 0
        # session_ids dropped since the last response, listed once as FAILED.
        self._dropped = []
        # (session_id, lift_name, result) entries of the last response.
        self._last_entries = []
        # session_id -> _DirectSession
        self._direct = {}
        # session_ids of direct sessions waiting for the slot
        self._direct_waiting = deque()
        # ('select' | 'direct', session_id) holding the slot, or None
        self._current = None

        self._selection_method = SELECTION_EXTERNAL
        self._ordering = ORDERING_FIFO
        self._fleet_priority = {}

    # ==================================================================
    # Public: settings and message handlers
    # ==================================================================

    def set_settings(self, selection_method=SELECTION_EXTERNAL,
                     ordering=ORDERING_FIFO, fleet_priority=None):
        """Apply validated settings; they affect the next selection."""
        self._selection_method = selection_method
        self._ordering = ordering
        self._fleet_priority = dict(fleet_priority or {})
        self._send_response()

    def on_select_request(self, msg):
        """
        Handle a LiftSelectRequest from the zone manager.

        REQUEST_END_SESSION removes the request only while it is still
        queued (see _cancel_queued). An AGV or human mode request is queued
        and served when its turn comes; a resend updates the queued copy, or
        is ignored once the request has been relayed; a queued resend with
        bad floors is ignored, keeping the queued copy. A new request is
        dropped (FAILED) if next_floor is empty or equals origin_floor, or if
        a lift still shows its session: its previous trip is not over yet.
        """
        self._handle_select_request(msg)
        self._send_response()

    def on_adapter_lift_request(self, msg):
        """
        Handle a LiftRequest from a fleet adapter.

        First updates the slot and select sessions (_track_slot), then
        applies the lift_supervisor rule: forward it unless another session
        holds the lift; an END_SESSION is forwarded only for the session
        holding the lift.
        """
        self._handle_adapter_lift_request(msg)
        self._send_response()

    def on_lift_state(self, state):
        """
        Handle a LiftState.

        Records the session it shows, selects the lift for a relayed select
        session, re-relays the served select request while no lift shows it
        (see _re_relay), and republishes the lift's active request or
        releases a session it shouldn't hold.
        """
        self._handle_lift_state(state)
        self._send_response()

    # ==================================================================
    # Private
    # ==================================================================

    # ------------------------------------------------------------------
    # Handlers (the work of the public handlers)

    def _handle_select_request(self, msg):
        """Do the work of on_select_request; the response is sent after it."""
        sid = msg.session_id
        if not sid:
            self._log_warn('Ignoring lift select request with no session_id')
            return

        if msg.request_type == LiftSelectRequest.REQUEST_END_SESSION:
            self._cancel_queued(sid)
            return

        if msg.request_type not in _SELECT_TYPES:
            self._log_warn(
                f'[{sid}] Ignoring lift select request with unknown '
                f'request type [{msg.request_type}]')
            return

        bad_floors = self._bad_floors(msg)
        session = self._select.get(sid)
        if session is not None:
            if not session.started:
                if bad_floors:
                    self._log_warn(
                        f'[{sid}] Ignoring resent lift select request: '
                        f'{bad_floors}; keeping the queued one')
                    return
                # Still queued: replace the queued copy; it keeps its place
                # in the queue.
                session.request = msg
                return
            if session.entered and not session.warned_resend:
                session.warned_resend = True
                self._log_warn(
                    f'[{sid}] Ignoring lift select request: the robot has '
                    f'entered lift [{session.lift}] and its session has not '
                    'ended. Its lift END_SESSION may have been missed.')
            return

        if bad_floors:
            self._dropped.append(sid)
            self._log_warn(f'[{sid}] Dropped lift select request: {bad_floors}')
            return

        showing = sorted(
            lift for lift, shown in self._lift_sessions.items()
            if shown == sid)
        if showing:
            # Its previous trip is not over until no lift shows the session.
            self._dropped.append(sid)
            self._log_warn(
                f'[{sid}] Dropped lift select request: lifts {showing} '
                'still show the session; end it first')
            return

        self._seq += 1
        self._select[sid] = _SelectSession(msg, self._seq)
        self._queue.append(sid)
        self._log_info(
            f'[{sid}] Queued lift select request from '
            f'[{msg.origin_floor}] to [{msg.next_floor}]')
        self._serve_next()

    def _handle_adapter_lift_request(self, msg):
        """Do the work of on_adapter_lift_request; the response is sent after it."""
        # Slot tracking sees every request, even one dropped below.
        self._track_slot(msg)

        current = self._active_sessions.get(msg.lift_name)
        is_end = msg.request_type == LiftRequest.REQUEST_END_SESSION

        if current is None:
            if not is_end:
                self._log_info(
                    f'[{msg.session_id}] Received new adapter lift request '
                    f'to [{msg.destination_floor}] with request type '
                    f'[{msg.request_type}]')
                self._store_and_publish(msg)
            return

        if current.session_id != msg.session_id:
            # Another session holds this lift: ignore, as lift_supervisor.
            return

        if is_end:
            msg.request_time = self._now()
            self._publish(msg)
            self._log_info(
                f'[{msg.session_id}] Published end lift session from '
                'lift manager')
            del self._active_sessions[msg.lift_name]
            return

        # Same timestamp so it doesn't confuse the comparison.
        compared = copy.deepcopy(msg)
        compared.request_time = current.request_time
        if compared != current:
            self._log_info(
                f'[{msg.session_id}] Received updated adapter lift request '
                f'to [{msg.destination_floor}] with request type '
                f'[{msg.request_type}]')
        self._store_and_publish(msg)

    def _handle_lift_state(self, state):
        """Do the work of on_lift_state; the response is sent after it."""
        self._lift_sessions[state.lift_name] = state.session_id
        sid = state.session_id
        session = self._select.get(sid) if sid else None
        if (session is not None and session.started and session.lift is None
                and self._allowed(session, state.lift_name)):
            session.lift = state.lift_name
            self._log_info(f'[{sid}] Selected lift [{state.lift_name}]')

        self._re_relay(state)

        request = self._active_sessions.get(state.lift_name)

        if request is not None:
            correct_floor = (
                request.destination_floor == state.destination_floor
                or (request.destination_floor == state.current_floor
                    and not state.destination_floor))
            if (not correct_floor
                    or request.door_state != state.door_state
                    or request.session_id != state.session_id):
                request.request_time = self._now()
                self._publish(request)
        elif sid and not self._is_reserved(sid, state.lift_name):
            # The lift shows a session with no active request and not
            # reserved for a select session: keep asking it to end so that
            # the lift gets released.
            release = LiftRequest()
            release.lift_name = state.lift_name
            release.destination_floor = state.current_floor
            release.session_id = sid
            release.request_time = self._now()
            release.request_type = LiftRequest.REQUEST_END_SESSION
            self._publish(release)

    # ------------------------------------------------------------------
    # Select sessions

    def _cancel_queued(self, sid):
        """
        Remove the select request sid if it is still queued.

        From a select REQUEST_END_SESSION. Nothing is relayed: the lift group
        adapter never saw a queued request. Once the request has been
        relayed, the select end is ignored; the session then ends only by
        the robot's lift END_SESSION for its selected lift (see
        _track_slot).
        """
        session = self._select.get(sid)
        if session is None:
            self._log_info(f'[{sid}] No queued lift select request to remove')
            return
        if session.started:
            self._log_info(
                f'[{sid}] Ignoring lift select end: the request was already '
                'relayed; end the lift session instead')
            return
        self._end_select(sid)

    def _end_select(self, sid):
        """
        End the select session sid.

        Called for the robot's lift END_SESSION for its selected lift, or
        for a select end while the request is still queued. Queued: it is
        removed. Started: it is forgotten and, if it held the slot, the next
        request is served.
        Nothing is relayed to the lift group adapter: an end there would not
        make a lift drop the session; the lift END_SESSION itself does.
        """
        session = self._select.pop(sid)
        if not session.started:
            self._queue.remove(sid)
            self._log_info(f'[{sid}] Removed queued lift select request')
            return

        self._log_info(f'[{sid}] Ended lift select session')
        # Lifts still showing the session are no longer held for it: the
        # supervisor rule releases them unless the robot holds a lift
        # session there.
        if self._current == ('select', sid):
            self._free_slot()

    @staticmethod
    def _bad_floors(msg):
        """
        Return why msg's floors can't be served, or None if they can.

        Entering is detected by a lift request for next_floor, so next_floor
        must be set and differ from origin_floor (the summon to origin_floor
        would otherwise count as entering).
        """
        if not msg.next_floor:
            return 'next_floor is empty'
        if msg.next_floor == msg.origin_floor:
            return f'next_floor equals origin_floor [{msg.origin_floor}]'
        return None

    def _choose_lifts(self, session):
        """
        Return (lifts to relay in chosen_lifts, reason if there are none).

        chosen_lifts from the zone manager (duplicates removed):
        - empty: the lifts parsed from lanes.
        - one or more: used only if all are among the lifts parsed from
          lanes; otherwise there are none.
        With internal selection and more than one lift, the lift manager
        then chooses one lift within that list.
        """
        request = session.request
        given = list(dict.fromkeys(request.chosen_lifts))
        parsed = list(self._candidate_lifts(request))
        route = (f'from [{request.origin_floor}] to [{request.next_floor}] '
                 f'for zone [{request.zone_name}]')
        if given:
            outside = [lift for lift in given if lift not in parsed]
            if outside:
                return [], (
                    f'chosen lifts {outside} are not among the lifts found '
                    f'by lane parsing {route} {parsed}')
            lifts = given
        else:
            lifts = parsed
            if not lifts:
                return [], f'no lift found by lane parsing {route}'

        if self._selection_method == SELECTION_INTERNAL and len(lifts) > 1:
            lift = self._internal_select(request, lifts)
            if not lift:
                return [], f'internal selection chose no lift from {lifts}'
            lifts = [lift]
        return lifts, None

    def _re_relay(self, state):
        """
        Relay the served select request again while no lift shows it.

        The lift group adapter may lose its reservation, e.g. when the lift
        never shows the session. While the select session holding the slot
        has no lift, every LiftState from the first lift of its relayed
        chosen_lifts (about once a second) relays it again, so a lost
        reservation is retried. Each re-relay is logged. How the lift group
        adapter treats the repeats is up to it.
        """
        if self._current is None or self._current[0] != 'select':
            return
        session = self._select[self._current[1]]
        if (session.lift is not None
                or state.lift_name != session.request.chosen_lifts[0]):
            return
        self._relay(session)
        self._log_info(
            f'[{session.request.session_id}] Re-relayed lift select request '
            f'with lifts {list(session.request.chosen_lifts)}: no lift shows '
            'the session yet')

    def _relay(self, session):
        """Stamp a copy of session's request and send it to the adapter."""
        relay = copy.deepcopy(session.request)
        relay.request_time = self._now()
        self._publish_select(relay)

    def _start_selection(self, session, chosen):
        """Give session the slot and relay it with chosen as chosen_lifts."""
        request = session.request
        sid = request.session_id
        request.chosen_lifts = chosen
        session.started = True
        self._current = ('select', sid)

        self._relay(session)
        self._log_info(
            f'[{sid}] Relayed lift select request with lifts {chosen}')

    # ------------------------------------------------------------------
    # Slot: one current request at a time

    def _free_slot(self):
        """Release the slot and serve whoever is next."""
        self._current = None
        self._serve_next()

    def _serve_next(self):
        """
        Give the free slot to the next waiting request, if any.

        Does nothing while the slot is held. Otherwise, in this order:
        1. A waiting direct session takes the slot (first come, first
           served). Entries that already ended or entered their lift are
           skipped.
        2. Else the next select request by _queue_key (fifo, or fleet
           priority then arrival) is taken off the queue. If
           _choose_lifts finds lifts for it, it is relayed and takes the
           slot. If not, it is dropped with a warning and the next one is
           tried, so a request with no lift never blocks the queue.
        Called when a select request arrives and whenever the slot is freed.
        """
        if self._current is not None:
            return

        while self._direct_waiting:
            sid = self._direct_waiting.popleft()
            direct = self._direct.get(sid)
            if direct is not None and not direct.entered:
                self._current = ('direct', sid)
                return

        while self._queue:
            sid = min(self._queue, key=self._queue_key)
            self._queue.remove(sid)
            session = self._select[sid]
            chosen, reason = self._choose_lifts(session)
            if chosen:
                self._start_selection(session, chosen)
                return
            del self._select[sid]
            self._dropped.append(sid)
            self._log_warn(f'[{sid}] Dropped lift select request: {reason}')

    def _queue_key(self, sid):
        """
        Sort key for a queued select request; lowest is served first.

        fifo: (arrival,). priority: (fleet rank, arrival); unlisted fleets
        rank last.
        """
        session = self._select[sid]
        if self._ordering == ORDERING_PRIORITY:
            rank = self._fleet_priority.get(fleet_of(sid), float('inf'))
            return (rank, session.seq)
        return (session.seq,)

    def _track_slot(self, msg):
        """
        Update the slot from a fleet adapter LiftRequest.

        Runs on every LiftRequest, even one the supervisor rule drops.

        Session with a select request (queued or started):
        - END_SESSION for the selected lift ends the select session (see
          _end_select). Before a lift is selected (queued, or relayed and
          waiting for a lift) every lift END is ignored: it is most likely
          a late end from the robot's previous trip. An end for another
          lift is ignored too.
        - A request to the selected lift for the select request's
          next_floor means the robot has entered: the slot is freed for
          the next selection. The select session itself stays until the
          robot's lift END_SESSION.

        Session with no select request (direct session):
        - The first request registers it with its floor. It takes the slot
          if free, otherwise waits ahead of queued select requests.
        - A later request for a different floor means it has entered: it
          gives up the slot (or its place in the wait list).
        - END_SESSION forgets it and gives up the slot.
        """
        sid = msg.session_id
        is_end = msg.request_type == LiftRequest.REQUEST_END_SESSION

        session = self._select.get(sid)
        if session is not None:
            if is_end:
                if session.lift is None:
                    # Likely a late end from the robot's previous trip.
                    self._log_info(
                        f'[{sid}] Ignoring lift end session for '
                        f'[{msg.lift_name}]: no lift selected yet for the '
                        'lift select session')
                elif msg.lift_name == session.lift:
                    self._log_info(
                        f'[{sid}] Lift end session for [{msg.lift_name}] '
                        'ends the lift select session')
                    self._end_select(sid)
                return
            if (session.lift is not None
                    and not session.entered
                    and msg.lift_name == session.lift
                    and msg.destination_floor == session.request.next_floor):
                session.entered = True
                self._log_info(
                    f'[{sid}] Entered lift [{session.lift}]; serving the '
                    'next lift selection')
                if self._current == ('select', sid):
                    self._free_slot()
            return

        direct = self._direct.get(sid)
        if is_end:
            if direct is not None:
                del self._direct[sid]
                self._leave_slot('direct', sid)
            return

        if direct is None:
            self._direct[sid] = _DirectSession(msg.destination_floor)
            if self._current is None:
                self._current = ('direct', sid)
            else:
                self._direct_waiting.append(sid)
            return

        if not direct.entered and msg.destination_floor != direct.first_floor:
            direct.entered = True
            self._leave_slot('direct', sid)

    def _leave_slot(self, kind, sid):
        """Take sid out of the wait list, and free the slot if it holds it."""
        if sid in self._direct_waiting:
            self._direct_waiting.remove(sid)
        if self._current == (kind, sid):
            self._free_slot()

    # ------------------------------------------------------------------
    # Response

    def _response_entries(self):
        """
        Return (session_id, lift_name, result) for each session, in order.

        From being served to waiting:
        1. The select session holding the slot: PROCEED with its lift once
           one is selected, else IDLE. Not listed once its robot has entered
           its lift (the slot then passes on), nor while a direct session
           holds the slot.
        2. Sessions dropped since the last response: FAILED.
        3. Queued select requests in serving order: IDLE.
        """
        entries = []
        if self._current is not None and self._current[0] == 'select':
            session = self._select[self._current[1]]
            entries.append((
                session.request.session_id, session.lift or '',
                LiftSelectState.RESULT_PROCEED if session.lift
                else LiftSelectState.RESULT_IDLE))
        entries += [(sid, '', LiftSelectState.RESULT_FAILED)
                    for sid in self._dropped]
        entries += [(sid, '', LiftSelectState.RESULT_IDLE)
                    for sid in sorted(self._queue, key=self._queue_key)]
        return entries

    def _send_response(self):
        """
        Publish a LiftSelectResponse if the list changed.

        Always published when a request was dropped, so every FAILED is
        seen, even if the list matches the previous one.
        """
        entries = self._response_entries()
        if entries == self._last_entries and not self._dropped:
            return
        self._last_entries = entries
        self._dropped = []

        now = self._now()
        response = LiftSelectResponse()
        response.response_time = now
        for sid, lift, result in entries:
            state = LiftSelectState()
            state.state_time = now
            # One session per state until robots share a lift.
            state.session_ids = [sid]
            state.lift_name = lift
            state.result = result
            response.states.append(state)
        self._publish_response(response)

    # ------------------------------------------------------------------
    # Lifts

    @staticmethod
    def _allowed(session, lift_name):
        """Whether lift_name is in the session's relayed chosen_lifts."""
        # A started session always has at least one chosen lift.
        return lift_name in session.request.chosen_lifts

    def _is_reserved(self, sid, lift_name):
        """
        Whether the lift is held for a select session.

        Its selected lift, or before a lift is selected, any lift in its
        relayed chosen_lifts. Such a lift is not released.
        """
        session = self._select.get(sid)
        if session is None or not session.started:
            return False
        if session.lift is not None:
            return lift_name == session.lift
        return self._allowed(session, lift_name)

    def _store_and_publish(self, msg):
        """Store msg as its lift's active request, stamp and publish it."""
        msg.request_time = self._now()
        self._active_sessions[msg.lift_name] = msg
        self._publish(msg)
