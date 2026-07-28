#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Application entry point wrapper for the probe-station automation."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Callable


@dataclass
class ProbeAutomationMain:
    """Owns the top-level run entry point.

    The hardware run loop is still kept in simple_01.py for compatibility with
    the current Spyder workflow. This wrapper gives us a clean place to move the
    main loop later without changing user-facing launch behavior again.
    """

    runner: Callable[[], None]

    def run(self) -> None:
        self.runner()
