#!/usr/bin/env python
#
#   Copyright (C) 2026 Sean D'Epagnier
#
# This Program is free software; you can redistribute it and/or
# modify it under the terms of the GNU General Public
# License as published by the Free Software Foundation; either
# version 3 of the License, or (at your option) any later version.

"""Injectable monotonic clock source for pypilot control and sensor logic.

Production code calls ``clock.monotonic()`` in place of ``time.monotonic()``.
By default this delegates dynamically to ``time.monotonic()``. Tests and
simulators can inject a deterministic clock via ``clock.override(...)`` or
``clock.set_clock(...)`` without mutating Python's global ``time`` module.
"""

import contextvars
import os
import sys
import time
from contextlib import contextmanager

# pypilot modules may be imported as either `pypilot.clock` or bare `clock`
# when `pypilot/` is added directly to sys.path. Deduplicate so both names
# share the same active clock state.
_alias = (
    "pypilot.clock"
    if __name__ == "clock"
    else ("clock" if __name__ == "pypilot.clock" else None)
)
_existing = sys.modules.get(_alias) if _alias else None
if (
    _existing is not None
    and _existing is not sys.modules.get(__name__)
    and getattr(_existing, "__file__", None)
    and os.path.realpath(_existing.__file__) == os.path.realpath(__file__)
):
    sys.modules[__name__] = _existing
else:
    _clock = contextvars.ContextVar("pypilot_clock", default=None)

    def _validate(source):
        if source is not None and not callable(source):
            raise TypeError("clock source must be callable or None")

    def monotonic():
        """Return the current monotonic time in seconds."""
        source = _clock.get()
        if source is None:
            return time.monotonic()
        return source()

    def get_clock():
        """Return the active monotonic clock callable."""
        source = _clock.get()
        return time.monotonic if source is None else source

    def set_clock(source):
        """Set the active monotonic clock callable (or None to restore default).

        Returns the previous custom clock callable, or None if the default was active.
        """
        _validate(source)
        previous = _clock.get()
        _clock.set(source)
        return previous

    def reset_clock():
        """Restore the default monotonic clock (``time.monotonic``)."""
        _clock.set(None)

    @contextmanager
    def override(source):
        """Temporarily override the monotonic clock within a ``with`` block."""
        _validate(source)
        token = _clock.set(source)
        try:
            yield time.monotonic if source is None else source
        finally:
            _clock.reset(token)
