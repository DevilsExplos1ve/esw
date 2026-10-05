"""Load local .env values as firmware build defines."""

from pathlib import Path

from SCons.Script import DefaultEnvironment


env = DefaultEnvironment()
env_file = Path(env.subst("$PROJECT_DIR")) / ".env"

if env_file.exists():
    for raw_line in env_file.read_text(encoding="utf-8").splitlines():
        line = raw_line.strip()
        if not line or line.startswith("#") or "=" not in line:
            continue
        key, value = line.split("=", 1)
        key = key.strip()
        value = value.strip().strip("\"'")
        if key in {"WIFI_SSID", "WIFI_PASSWORD"}:
            env.Append(CPPDEFINES=[(key, '"' + value.replace('\\', '\\\\').replace('"', '\\"') + '"')])
