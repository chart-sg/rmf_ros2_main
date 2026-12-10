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

"""Lift selection by the lift manager itself (selection_method internal)."""


def select_lift(request, candidate_lifts):
    """
    Choose one lift for request.

    With selection_method internal, the chosen lift becomes the request's
    only chosen_lifts entry before it is relayed to the lift group adapter.
    Called only with two or more lifts: the lifts parsed from lanes, or the
    zone manager's chosen_lifts when they are all among them. Not built
    yet: internal is refused as a setting until it is.

    request: LiftSelectRequest being served.
    candidate_lifts: lift names to choose within, two or more.
    Return the lift name, or None if no lift can be chosen.
    """
    raise NotImplementedError('internal lift selection is not built yet')
