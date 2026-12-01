set positional-arguments
set shell := ["bash", "-euo", "pipefail", "-c"]

# WSL compat
# - render on the GPU through D3D12
# - uv cache and .venv are on different filesystems under WSL
export GALLIUM_DRIVER := "d3d12"
export UV_LINK_MODE := "copy"

# Python versions of Blender 4.5 and 5.2, to download wheels for
wheel_pythons := "3.11 3.13"
site_packages := '$(echo "$PWD"/.venv/lib/python3.*/site-packages)'
config := '$HOME/.config/blender/$(basename blender/active/?.?)'
x11_env := "WAYLAND_DISPLAY=none MESA_LOADER_DRIVER_OVERRIDE=d3d12"

use version:
    dir=$(ls -d blender/blender-{{version}}.*-linux-x64 | sort -V | tail -1); \
    ln -sfnr "$dir" blender/active
    UV_PYTHON="$(realpath blender/active/*/python/bin/python3.??)" uv sync --locked

blender *args: check-active
    uv sync --locked
    {{x11_env}} \
    PYTHONNOUSERSITE=1 PYTHONPATH="{{site_packages}}" \
    blender/active/blender --python-use-system-env "$@"

blender-addon *args: check-extensions ensure-wheels
    profile=$(mktemp -d); \
    trap 'rm -rf "$profile"' EXIT; \
    mkdir -p "$profile/extensions/user_default"; \
    ln -s "$PWD/urmoco" "$profile/extensions/user_default/urmoco"; \
    {{x11_env}} BLENDER_USER_RESOURCES="$profile" \
    blender/active/blender --python-expr "{{enable_extension_python}}" "$@"

blender-addon-legacy *args: check-active
    uv sync --locked
    profile=$(mktemp -d); \
    trap 'rm -rf "$profile"' EXIT; \
    mkdir -p "$profile/scripts/addons"; \
    ln -s "$PWD/urmoco" "$profile/scripts/addons/urmoco"; \
    {{x11_env}} BLENDER_USER_RESOURCES="$profile" BLENDER_USER_SCRIPTS="$profile/scripts" \
    PYTHONNOUSERSITE=1 PYTHONPATH="{{site_packages}}" \
    blender/active/blender --python-use-system-env --python-expr "{{enable_legacy_python}}" "$@"

version: check-active
    @basename "$(readlink blender/active)"

test *args: check-active
    uv run --locked pytest "$@"

link: check-extensions ensure-wheels (symlink "extensions/user_default" "scripts/addons")

link-legacy: check-active (symlink "scripts/addons" "extensions/user_default")

unlink: check-active (unlink-from "extensions/user_default")

unlink-legacy: check-active (unlink-from "scripts/addons")

build: check-extensions wheels
    rm -f dist/urmoco-*.zip
    blender/active/blender --factory-startup --command extension validate urmoco
    blender/active/blender --factory-startup --command extension build \
        --source-dir urmoco --output-dir dist
    cp assets/* dist

build-legacy:
    mkdir -p dist
    rm -f dist/urmoco.zip
    zip -qr dist/urmoco.zip urmoco -x 'urmoco/wheels/*' urmoco/blender_manifest.toml \
        '*/__pycache__/*' '*/.pytest_cache/*' '*/test_*.py'
    cp assets/* dist

test-install: build
    profile=$(mktemp -d); \
    trap 'rm -rf "$profile"' EXIT; \
    BLENDER_USER_RESOURCES="$profile" blender/active/blender --factory-startup \
        --command extension install-file -r user_default --enable dist/urmoco-*.zip

enable_extension_python := "import addon_utils; addon_utils.enable('bl_ext.user_default.urmoco', default_set=True)"
enable_legacy_python := "import addon_utils; addon_utils.enable('urmoco', default_set=True)"
legacy_install_python := "import addon_utils, bpy; " + \
    "bpy.ops.preferences.addon_install(filepath='dist/urmoco.zip'); " + \
    "assert addon_utils.enable('urmoco', default_set=True)"

test-install-legacy: check-active build-legacy
    uv sync --locked
    profile=$(mktemp -d); \
    trap 'rm -rf "$profile"' EXIT; \
    BLENDER_USER_RESOURCES="$profile" BLENDER_USER_SCRIPTS="$profile/scripts" \
    PYTHONNOUSERSITE=1 PYTHONPATH="{{site_packages}}" \
    blender/active/blender --background --factory-startup --python-use-system-env \
        --python-exit-code 1 --python-expr "{{legacy_install_python}}"

[private]
check-active:
    @[[ -x blender/active/blender ]] || { echo "Run first: just use <version>" >&2; exit 1; }

[private]
check-extensions: check-active
    @[[ ! -d blender/active/3.6 ]] || \
    { echo "3.6 has no extensions: switch to 4.5+ or use the -legacy recipe" >&2; exit 1; }

[private]
ensure-wheels:
    compgen -G 'urmoco/wheels/*.whl' >/dev/null || "{{just_executable()}}" wheels

[private]
wheels:
    rm -rf urmoco/wheels
    mkdir -p dist
    uv export --quiet --locked --no-dev --no-hashes --no-emit-project -o dist/requirements.txt
    for python in {{wheel_pythons}}; do \
        uvx pip download --quiet -r dist/requirements.txt --no-deps --only-binary=:all: \
            --implementation cp --python-version "$python" \
            --platform manylinux_2_28_x86_64 --platform manylinux2014_x86_64 \
            -d urmoco/wheels; \
    done
    rm dist/requirements.txt
    scripts/update_manifest_wheels.py

[private]
symlink into other:
    config="{{config}}"; \
    mkdir -p "$config/{{into}}"; \
    ln -sfnT "$PWD/urmoco" "$config/{{into}}/urmoco"; \
    if [[ -L "$config/{{other}}/urmoco" ]]; then rm "$config/{{other}}/urmoco"; fi

[private]
unlink-from dir:
    link="{{config}}/{{dir}}/urmoco"; \
    if [[ -L "$link" ]]; then rm "$link"; echo "Unlinked $link"; \
    elif [[ -e "$link" ]]; then echo "$link is not a symlink, not touching it" >&2; exit 1; \
    else echo "Not linked: $link"; fi
