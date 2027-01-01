#!/usr/bin/env bash
# Run in the Humble container. Only the child process inherits this overlay.
if [[ ${BASH_SOURCE[0]} != "$0" ]]; then
    echo "Execute this script. Use the shell subcommand for an interactive session." >&2
    return 2
fi
set -eo pipefail
case "${1:-}" in
    create|check|shell) (( $# == 1 )) || exit 2 ;;
    run) (( $# >= 2 )) || { echo "Missing command after run." >&2; exit 2; } ;;
    *) echo "Usage: $0 create | check | run COMMAND ... | shell" >&2; exit 2 ;;
esac
here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)
root=$(cd "$here/../.." && pwd -P)
lock=$here/requirements-scipy.txt
name=${TB3_SCIPY_NAME:-tb3-np1264-sp1153}
[[ $name =~ ^[a-zA-Z0-9][a-zA-Z0-9._-]*$ ]] || exit 2
venv=$(dirname "$root")/.venvs/$name
site=$venv/lib/python3.10/site-packages
python=$venv/bin/python3
digest=$(sha256sum "$lock" | cut -d' ' -f1)

if [[ ! -r /opt/ros/humble/setup.bash ]]; then
    echo "Run inside the ROS 2 Humble container." >&2
    exit 2
fi
/usr/bin/python3 -I -c 'import platform, sys
if sys.version_info[:2] != (3, 10) or platform.machine() != "x86_64":
    sys.exit("Expected system CPython 3.10 on Linux x86_64")'

if [[ $1 == create ]]; then
    # mkdir is exclusive. Never reinstall into a running or incomplete environment.
    mkdir -p "$(dirname "$venv")"
    mkdir "$venv"
    /usr/bin/python3 -I -m venv --system-site-packages "$venv"
    options=()
    if [[ -n ${TB3_WHEELHOUSE:-} ]]; then
        options=(--no-index --find-links "$TB3_WHEELHOUSE")
    fi
    # Force a private copy even when pip sees the same version in /usr/local.
    PIP_CONFIG_FILE=/dev/null "$python" -I -m pip --isolated --disable-pip-version-check \
        install --no-cache-dir --only-binary=:all: --ignore-installed --require-hashes \
        "${options[@]}" -r "$lock"
elif [[ ! -x $python || ! -f $venv/.tb3-lock || $(<"$venv/.tb3-lock") != "$digest" ]]; then
    echo "Missing or stale $venv. Use create with an unused TB3_SCIPY_NAME." >&2
    exit 2
fi
for package in numpy scipy cv2; do
    if [[ ! -r $site/$package/__init__.py ]]; then
        echo "Missing private $package under $site. Refusing system fallback." >&2
        exit 2
    fi
done
# A later pip upgrade can leave the module name and the original lock marker intact.
while read -r pin _; do
    [[ $pin == *==* ]] || continue
    dist=${pin%%==*}
    if [[ ! -r $site/${dist//-/_}-${pin#*==}.dist-info/METADATA ]]; then
        echo "Missing private metadata for $pin. Rebuild under a new TB3_SCIPY_NAME." >&2
        exit 2
    fi
done < "$lock"
unset PYTHONHOME
export PYTHONNOUSERSITE=1
source /opt/ros/humble/setup.bash
if [[ -f $root/install/local_setup.bash ]]; then
    source "$root/install/local_setup.bash"
fi
source "$venv/bin/activate"
if [[ $VIRTUAL_ENV != "$venv" ]]; then
    echo "Relocated virtual environment. Recreate it at the current path." >&2
    exit 2
fi
# The installed ROS Python entry points still start /usr/bin/python3.
# Put the locked wheels first for those children as well as the venv interpreter.
export PYTHONPATH="$site:$root/src/disaster_recovery${PYTHONPATH:+:$PYTHONPATH}"
case "$1" in
    create|check)
        "$python" -m pip check
        "$python" -W error "$here/verify_scipy_env.py"
        if [[ $1 == create ]]; then
            printf '%s\n' "$digest" > "$venv/.tb3-lock"
        fi
        ;;
    run) shift; exec "$@" ;;
    shell) exec bash --noprofile --norc -i ;;
esac
