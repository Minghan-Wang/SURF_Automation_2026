#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""User-facing prompt and parsing helpers."""

from __future__ import annotations

import os
import re


class UserInput:
    """Small helpers for interactive Spyder console prompts."""

    @staticmethod
    def parse_value_with_suffix(text: str, *, quantity: str) -> float:
        value_text = text.strip().replace(" ", "")
        match = re.fullmatch(
            r"([-+]?(?:\d+(?:\.\d*)?|\.\d+))([mun]?)([A-Za-z]*)",
            value_text,
        )
        if not match:
            raise ValueError(f"Invalid {quantity} value {text!r}")

        value = float(match.group(1))
        prefix = match.group(2).lower()
        unit = match.group(3).lower()
        if quantity == "voltage":
            if unit not in {"", "v"}:
                raise ValueError(f"Invalid voltage unit in {text!r}; use V or mV.")
            if prefix == "m":
                return value / 1000.0
            if prefix:
                raise ValueError(f"Invalid voltage prefix in {text!r}; use V or mV.")
            return value

        if quantity == "current":
            if unit not in {"", "a"}:
                raise ValueError(f"Invalid current unit in {text!r}; use A, mA, or uA.")
            if prefix == "u":
                return value * 1e-6
            if prefix == "m":
                return value * 1e-3
            if prefix == "n":
                return value * 1e-9
            return value

        raise ValueError(f"Unsupported quantity {quantity!r}")

    @staticmethod
    def prompt_float_with_suffix(
        prompt: str,
        *,
        default: float,
        quantity: str,
    ) -> float:
        value = input(prompt).strip()
        if not value:
            return default
        try:
            return UserInput.parse_value_with_suffix(value, quantity=quantity)
        except ValueError as exc:
            print(f"{exc}; using default {default:g}.")
            return default

    @staticmethod
    def prompt_int(
        prompt: str,
        *,
        default: int,
        minimum: int = 1,
        maximum: int | None = None,
    ) -> int:
        value = input(prompt).strip()
        if not value:
            return default
        try:
            parsed = max(minimum, int(value))
            if maximum is not None:
                parsed = min(maximum, parsed)
            return parsed
        except ValueError:
            print(f"Invalid integer {value!r}; using default {default}.")
            return default

    @staticmethod
    def choose_data_directory(default_data_dir: str) -> str:
        print("\nSelect Data Saving Directory:")
        print(f"  Press ENTER for default: {default_data_dir}")
        raw = input("Data directory: ").strip().strip('"')
        chosen_dir = raw or default_data_dir
        return os.path.abspath(os.path.expanduser(chosen_dir))
