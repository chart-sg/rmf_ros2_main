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

"""Find the lifts that can serve a lift select request."""


def candidate_lifts(request):
    """
    Return the lifts that may serve request, to fill its chosen_lifts.

    Lifts come from lane parsing only (lifts the robot can reach on the nav
    graph from origin_floor to next_floor), never from lift_states.

    Not built yet: returns no lifts, so every select request is dropped
    until it is (chosen_lifts from the zone manager must be among these
    lifts).

    request: LiftSelectRequest.
    """
    return []
