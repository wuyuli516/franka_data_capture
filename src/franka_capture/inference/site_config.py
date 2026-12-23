"""Read hardware addresses, camera serials and paths from ignored site configuration."""

import json
from pathlib import Path

DEFAULT_SITE_CONFIG = Path(".run/policy-ui/site.json")


def load_site_config(path: Path) -> dict[str, str]:
    """Read a local JSON object whose values are text."""
    try:
        values = json.loads(path.read_text(encoding="utf-8"))
    except FileNotFoundError:
        if path != DEFAULT_SITE_CONFIG:
            raise ValueError(f"Local inference configuration does not exist: {path}") from None
        return {}
    if not isinstance(values, dict) or any(not isinstance(value, str) or not value for value in values.values()):
        raise ValueError("Local inference configuration must be a JSON object with nonempty text values.")
    return values
