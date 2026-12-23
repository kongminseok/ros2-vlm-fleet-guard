"""Boot-time contract validator verifying tools.yaml matches Python handler signatures."""

from __future__ import annotations

import inspect
from collections.abc import Callable
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import yaml

DEFAULT_TOOLS_YAML = Path(__file__).resolve().parent / "tools.yaml"


class BootContractError(RuntimeError):
    """Raised at server startup when YAML tool declarations diverge from Python code."""


@dataclass(frozen=True)
class ToolContract:
    name: str
    description: str
    parallel_safe: bool
    requires_plan_hash: bool
    parameters: dict[str, dict[str, Any]]


def load_tool_contracts(yaml_path: Path | str = DEFAULT_TOOLS_YAML) -> dict[str, ToolContract]:
    raw = yaml.safe_load(Path(yaml_path).read_text(encoding="utf-8"))
    contracts: dict[str, ToolContract] = {}
    for entry in raw.get("tools", []):
        name = entry["name"]
        if name in contracts:
            raise BootContractError(f"Duplicate tool declaration in YAML: '{name}'")
        contracts[name] = ToolContract(
            name=name,
            description=entry["description"],
            parallel_safe=bool(entry.get("parallel_safe", False)),
            requires_plan_hash=bool(entry.get("requires_plan_hash", False)),
            parameters=entry.get("parameters") or {},
        )
    return contracts


def validate_tool_contracts(
    handlers: dict[str, Callable[..., Any]],
    yaml_path: Path | str = DEFAULT_TOOLS_YAML,
) -> dict[str, ToolContract]:
    """Fail-fast check ensuring YAML catalog and Python tool implementations stay 1:1."""
    contracts = load_tool_contracts(yaml_path)
    errors: list[str] = []

    yaml_names = set(contracts)
    code_names = set(handlers)
    missing_in_code = sorted(yaml_names - code_names)
    missing_in_yaml = sorted(code_names - yaml_names)
    if missing_in_code:
        errors.append(f"Tools declared in YAML but missing in Python handlers: {missing_in_code}")
    if missing_in_yaml:
        errors.append(f"Handlers implemented in Python but missing in YAML: {missing_in_yaml}")

    for name in sorted(yaml_names & code_names):
        contract = contracts[name]
        sig = inspect.signature(handlers[name])
        code_params = {
            p_name: p
            for p_name, p in sig.parameters.items()
            if p_name != "self"
            and p.kind not in (inspect.Parameter.VAR_POSITIONAL, inspect.Parameter.VAR_KEYWORD)
        }
        yaml_params = set(contract.parameters)
        code_param_names = set(code_params)
        if yaml_params != code_param_names:
            errors.append(
                f"Tool '{name}' parameter mismatch: YAML={sorted(yaml_params)} vs Code={sorted(code_param_names)}"
            )
            continue
        for p_name, meta in contract.parameters.items():
            param = code_params[p_name]
            is_required_code = param.default is inspect.Parameter.empty
            is_required_yaml = bool(meta.get("required", False))
            if is_required_code != is_required_yaml:
                errors.append(
                    f"Tool '{name}.{p_name}' required mismatch: YAML={is_required_yaml} vs Code={is_required_code}"
                )

    if errors:
        raise BootContractError("Boot contract validation failed:\n- " + "\n- ".join(errors))
    return contracts
