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

"""Validate and parse the lift manager's parameters."""

from .lift_manager_core import ORDERING_FIFO
from .lift_manager_core import ORDERING_PRIORITY
from .lift_manager_core import SELECTION_EXTERNAL
from .lift_manager_core import SELECTION_INTERNAL

SELECTION_METHOD = 'selection_method'
ORDERING = 'ordering'
FLEET_PRIORITY_PREFIX = 'fleet_priority.'
SELECTION_METHODS = (SELECTION_EXTERNAL, SELECTION_INTERNAL)
# Known but refused until internal selection is built.
NOT_IMPLEMENTED_SELECTION_METHODS = (SELECTION_INTERNAL,)
ORDERINGS = (ORDERING_FIFO, ORDERING_PRIORITY)

# Defaults, declared at startup when not given.
DEFAULTS = {
    SELECTION_METHOD: SELECTION_EXTERNAL,
    ORDERING: ORDERING_FIFO,
}

# Parameters ROS adds on its own; accepted without validation.
PASSTHROUGH = ('use_sim_time', 'start_type_description_service')
PASSTHROUGH_PREFIXES = ('qos_overrides.',)


def is_passthrough(name):
    """Whether the parameter belongs to ROS, not the lift manager."""
    return name in PASSTHROUGH or name.startswith(PASSTHROUGH_PREFIXES)


def validate(params):
    """
    Return a list of errors for params, a dict of name -> value.

    A value of None means the parameter is being deleted, which is refused.
    """
    errors = []
    for name, value in params.items():
        if is_passthrough(name):
            continue
        if value is None:
            errors.append(f'{name}: deleting parameters is not allowed')
        elif name == SELECTION_METHOD:
            if value not in SELECTION_METHODS:
                errors.append(
                    f'{name}: must be one of {list(SELECTION_METHODS)}, '
                    f'got {value!r}')
            elif value in NOT_IMPLEMENTED_SELECTION_METHODS:
                errors.append(f'{name}: {value!r} is not implemented yet')
        elif name == ORDERING:
            if value not in ORDERINGS:
                errors.append(
                    f'{name}: must be one of {list(ORDERINGS)}, '
                    f'got {value!r}')
        elif name.startswith(FLEET_PRIORITY_PREFIX):
            if not name[len(FLEET_PRIORITY_PREFIX):]:
                errors.append(f'{name}: fleet name is missing')
            elif (isinstance(value, bool) or not isinstance(value, int)
                    or value < 0):
                errors.append(
                    f'{name}: must be a non-negative integer, got {value!r}')
        else:
            errors.append(f'{name}: unknown parameter')
    return errors


def parse(params):
    """Return the core settings from validated params, as keyword args."""
    return {
        'selection_method': params.get(
            SELECTION_METHOD, DEFAULTS[SELECTION_METHOD]),
        'ordering': params.get(ORDERING, DEFAULTS[ORDERING]),
        'fleet_priority': {
            name[len(FLEET_PRIORITY_PREFIX):]: value
            for name, value in params.items()
            if name.startswith(FLEET_PRIORITY_PREFIX)
        },
    }
