"""JSON Schema validation and default filling for the YAML inputs.

The schemas in schema/*.schema.json are the single source of truth: they
validate the inputs here and give editors autocompletion through
yaml-language-server (`# yaml-language-server: $schema=...`).
"""
from __future__ import annotations

import copy
import json
from functools import lru_cache
from typing import Any

from .paths import schema_dir


@lru_cache(maxsize=None)
def load_schema(name: str) -> dict:
    with open(schema_dir() / name, encoding="utf-8") as f:
        return json.load(f)


def _validator(name: str):
    from jsonschema import Draft202012Validator, RefResolver

    base = schema_dir().as_uri() + "/"
    store = {base + p.name: load_schema(p.name) for p in schema_dir().glob("*.schema.json")}
    schema = load_schema(name)
    resolver = RefResolver(base_uri=base + name, referrer=schema, store=store)
    return Draft202012Validator(schema, resolver=resolver)


def _where(path) -> str:
    out = ""
    for part in path:
        out += f"[{part}]" if isinstance(part, int) else (f".{part}" if out else str(part))
    return out or "(top level)"


def _required_only(branches) -> list[str] | None:
    """For oneOf/anyOf made only of {required: [...]}, the field names involved."""
    names = []
    for b in branches:
        if set(b) != {"required"}:
            return None
        names += b["required"]
    return names


def _message(error) -> str:
    branches = error.schema.get(error.validator) if error.validator in ("oneOf", "anyOf") else None
    names = _required_only(branches) if isinstance(branches, list) else None
    if names:
        present = [n for n in names if isinstance(error.instance, dict) and n in error.instance]
        if error.validator == "oneOf" and present:
            return f"give only one of {', '.join(names)} (found {', '.join(present)})"
        return f"needs {'exactly' if error.validator == 'oneOf' else 'at least'} one of: {', '.join(names)}"
    if error.validator == "not" and isinstance(error.instance, dict) and {"yaw", "yaw_deg"} <= set(error.instance):
        return "give yaw (rad) or yaw_deg, not both"
    if error.validator == "additionalProperties":
        return error.message.replace("Additional properties are not allowed", "unknown field(s)")
    if error.context:
        from jsonschema.exceptions import best_match

        inner = best_match(error.context)
        return f"{_where(inner.relative_path) + ': ' if inner.relative_path else ''}{inner.message}"
    return error.message


def validate(instance: Any, schema_name: str, label: str) -> list[str]:
    """Return human-readable problems, e.g. 'robots.yaml: robots[1].pose: 'x' is a required property'."""
    errors = sorted(_validator(schema_name).iter_errors(instance), key=lambda e: list(map(str, e.absolute_path)))
    return [f"{label}: {_where(e.absolute_path)}: {_message(e)}" for e in errors]


def apply_defaults(instance: Any, schema_name: str) -> Any:
    """Fill `default` values from the schema into instance (in place) and return it.

    Handles properties, items, $ref, allOf and oneOf/anyOf branches that are
    discriminated by a `type` const (the sensor list). Run it on valid input only.
    """
    _fill(instance, load_schema(schema_name), schema_name)
    return instance


def _resolve(node: dict, doc: str) -> tuple[dict, str]:
    while "$ref" in node:
        ref = node["$ref"]
        target_doc, _, pointer = ref.partition("#")
        doc = target_doc or doc
        node = load_schema(doc)
        for part in [p for p in pointer.split("/") if p]:
            node = node[part]
    return node, doc


def _fill(instance: Any, node: dict, doc: str) -> None:
    node, doc = _resolve(node, doc)
    for sub in node.get("allOf", []):
        _fill(instance, sub, doc)
    for key in ("oneOf", "anyOf"):
        for branch in node.get(key, []):
            resolved, bdoc = _resolve(branch, doc)
            const = resolved.get("properties", {}).get("type", {}).get("const")
            if const is not None and isinstance(instance, dict) and instance.get("type") == const:
                _fill(instance, branch, doc)
    if isinstance(instance, dict):
        for name, sub in node.get("properties", {}).items():
            if name not in instance:
                default = sub.get("default", _resolve(sub, doc)[0].get("default"))
                if default is not None:
                    instance[name] = copy.deepcopy(default)
            if name in instance:
                _fill(instance[name], sub, doc)
    elif isinstance(instance, list) and isinstance(node.get("items"), dict):
        for item in instance:
            _fill(item, node["items"], doc)
