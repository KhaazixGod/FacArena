"""Errors raised while loading, resolving and compiling a run."""
from __future__ import annotations


class FacArenaError(Exception):
    """Base class; the message is meant for the person who wrote the YAML."""


class CompileError(FacArenaError):
    """One or more problems found in the inputs; nothing was started."""

    def __init__(self, errors: list[str], warnings: list[str] | None = None):
        self.errors = list(errors)
        self.warnings = list(warnings or [])
        super().__init__(self.report())

    def report(self) -> str:
        lines = [f"{len(self.errors)} error(s):"] + [f"  - {e}" for e in self.errors]
        if self.warnings:
            lines += [f"{len(self.warnings)} warning(s):"] + [f"  - {w}" for w in self.warnings]
        return "\n".join(lines)


class DescriptionError(FacArenaError):
    """A robot description could not be found, expanded or resolved."""
