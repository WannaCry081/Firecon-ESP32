"""
Pre-build script: reads .env and generates include/env.h
"""

import os
import sys

Import("env")  # noqa: F821 — PlatformIO (SCons) injects this

project_dir = env["PROJECT_DIR"]
env_file = os.path.join(project_dir, ".env")
out_file = os.path.join(project_dir, "include", "env.h")

# Comma-separated keys that become C array initializers
ARRAY_KEYS = {"ALERT_PHONE_NUMBERS", "ALERT_EMAIL_LIST"}


def strip_wrapping_quotes(value):
    value = value.strip()
    if len(value) >= 2 and value[0] == value[-1] and value[0] in ("'", '"'):
        return value[1:-1]
    return value


def c_string_literal(value):
    value = strip_wrapping_quotes(value)
    value = value.replace("\\", "\\\\").replace('"', '\\"')
    return f'"{value}"'


def load_env(path):
    values = {}
    with open(path, "r") as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith("#"):
                continue
            key, _, val = line.partition("=")
            values[key.strip()] = val.strip()
    return values


def generate_header(values):
    lines = [
        "// Auto-generated from .env — do not edit manually.",
        "#ifndef ENV_H",
        "#define ENV_H",
        "",
    ]
    for key, val in values.items():
        if key in ARRAY_KEYS:
            raw = strip_wrapping_quotes(val)
            items = [item.strip() for item in raw.split(",") if item.strip()]
            arr = ", ".join(c_string_literal(item) for item in items)
            lines.append(f"#define {key} {{ {arr} }}")
        else:
            lines.append(f"#define {key} {c_string_literal(val)}")
    lines += ["", "#endif", ""]
    return "\n".join(lines)


if not os.path.exists(env_file):
    example = os.path.join(project_dir, ".env.example")
    print(f"ERROR: .env not found. Copy .env.example to .env and fill in your values.")
    print(f"  cp {example} {env_file}")
    sys.exit(1)

values = load_env(env_file)
header = generate_header(values)

# Only write if changed to avoid unnecessary rebuilds.
needs_write = True
if os.path.exists(out_file):
    with open(out_file, "r") as f:
        if f.read() == header:
            needs_write = False

if needs_write:
    with open(out_file, "w") as f:
        f.write(header)
    print("Generated include/env.h from .env")
