#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
set -euo pipefail
export LC_ALL=C

usage() {
    cat <<'HELP'
Usage: ./docker/container.sh COMMAND [OPTIONS]
  build [--device]     Build the development image and optionally the device image
  setup [--device]     Prepare missing images and check the offline tools
  doctor [--device [--usb PATH]...]
                       Check images and optional host permissions without opening a board
  start                Prepare and start this checkout's offline development shell
  enter [-- COMMAND]   Start if needed, then run Bash or COMMAND inside the shell
  stop                 Remove this checkout's development container only
  device [--usb PATH]... [--files DIR] [--ethernet] [-- COMMAND]
                       Run the device image once. No endpoints are granted by default.
                       --ethernet opts into the Docker bridge for HAT connections.
  help                 Print this help

Set DOCKER_NAME_SUFFIX=_other to use a second checkout alongside the first.
HELP
}

fail() { echo "Cyclo: $*" >&2; exit 1; }
caller=$PWD
action=${1:-help}
shift || :
case "$action" in
    -h|--help|help) usage; exit ;;
    build|setup|doctor|start|enter|stop|device) ;;
    *) usage >&2; fail "unknown command '$action'" ;;
esac
want_device=false
case "$action" in
    build|setup|doctor)
        if [[ ${1:-} == --device ]]; then want_device=true; shift; fi ;;
    device) want_device=true ;;
    enter) if [[ ${1:-} == -- ]]; then shift; fi ;;
esac
if [[ $action != enter && $action != device && $# != 0 ]] &&
   [[ $action != doctor || $want_device != true ]]; then
    fail "unexpected argument '$1' for $action"
fi

unset CDPATH
cd -P "$(dirname "$0")/.."
CYCLO_UID=$(id -u)
CYCLO_GID=$(id -g)
export CYCLO_UID CYCLO_GID
[[ $CYCLO_UID != 0 ]] || fail "run the launcher as your regular user, without sudo"
command -v docker >/dev/null || fail "install Docker with the Compose plugin"
docker compose version >/dev/null || fail "install Docker Compose with --wait support"
platform=$(docker version --format '{{.Server.Os}}/{{.Server.Arch}}') ||
    fail "check that the Docker daemon is running and accessible"
platform=${DOCKER_DEFAULT_PLATFORM:-$platform}
case "$platform" in
    linux/amd64|linux/arm64|linux/arm64/v8) ;;
    *) fail "select a Linux amd64 or arm64 Docker engine" ;;
esac
# Keep these names separate from the existing production Docker project.
export DOCKER_NAME_SUFFIX=${DOCKER_NAME_SUFFIX:-}
[[ $DOCKER_NAME_SUFFIX =~ ^[a-z0-9_-]*$ ]] || fail "use lowercase letters, digits, _ or - in DOCKER_NAME_SUFFIX"
[[ $DOCKER_NAME_SUFFIX != -device* ]] || fail "DOCKER_NAME_SUFFIX starting with -device is reserved for device images"
project=cyclo_firmware_dev$DOCKER_NAME_SUFFIX
compose() {
    docker compose --env-file /dev/null -p "$project" -f docker/docker-compose.yml "$@"
}

# Compose can replace a same-named service from a different checkout on up.
if [[ $action == start || $action == enter || $action == stop ]]; then
    existing=$(compose ps --all --quiet cyclo_firmware)
    if [[ -n $existing ]]; then
        owner=$(docker container inspect --format '{{index .Config.Labels "com.docker.compose.project.working_dir"}}' "$existing")
        [[ $owner == "$PWD/docker" ]] ||
            fail "$project belongs to $owner. Set DOCKER_NAME_SUFFIX=_other for this checkout"
    fi
    if [[ $action == stop ]]; then
        compose rm --stop --force cyclo_firmware
        exit
    fi
fi

# One-shot checks never mount the checkout. Only explicit device runs can
# request Linux device nodes or a read-only firmware directory.
isolated=(--rm --pull=never --read-only --cap-drop ALL
          --security-opt no-new-privileges --tmpfs /tmp:mode=1777
          --user "$CYCLO_UID:$CYCLO_GID")
check_image() {
    echo "Checking ${tags[$1]}"
    docker run "${isolated[@]}" --network none "${ids[$1]}" cyclo-doctor "$1" ||
        fail "$1 check failed. Review the error and run ./docker/container.sh build$2"
}

endpoint() {
    local path host
    [[ $(uname -s) == Linux ]] || fail "direct USB requires a local Linux Docker engine"
    host=$(docker context inspect --format '{{.Endpoints.docker.Host}}')
    [[ $host == unix://* ]] || fail "select a local Docker engine for USB"
    [[ -c ${1:-} ]] || fail "--usb requires an existing serial or ST-LINK device"
    path=$(readlink -f -- "$1")
    [[ $path =~ ^/dev/(tty(USB|ACM)[0-9]+|bus/usb/[0-9]{3}/[0-9]{3})$ ]] ||
        fail "unsupported USB device $path"
    [[ -r $path && -w $path ]] || fail "no read/write permission for $path, check host udev rules and groups"
    echo "$path"
}

run_device() {
    local path gid network=none
    cd "$caller"
    while (( $# )); do
        case "$1" in
            --ethernet) network=bridge; shift ;;
            --files)
                [[ -d ${2:-} && $2 != *,* ]] || fail "--files requires a directory without commas"
                path=$(cd -P -- "$2" && pwd)
                case "$path" in
                    /|/dev|/dev/*|/proc|/proc/*|/sys|/sys/*|/run|/run/*|*,*)
                        fail "select a firmware directory" ;;
                esac
                # A read-only mount still permits connections to Unix sockets.
                local special
                special=$(find "$path" \( -type s -o -type c -o -type b \) -print -quit)
                [[ -z $special ]] || fail "select a directory without sockets or devices"
                isolated+=(--mount "type=bind,src=$path,dst=/files,readonly")
                shift 2 ;;
            --usb)
                path=$(endpoint "${2:-}")
                gid=$(stat -c %g "$path")
                isolated+=(--device "$path:$path:rw" --group-add "$gid")
                shift 2 ;;
            --) shift; break ;;
            *) fail "unexpected device argument '$1', put -- before COMMAND" ;;
        esac
    done
    if [[ -t 0 && -t 1 ]]; then isolated+=(-it); else isolated+=(-i); fi
    docker run "${isolated[@]}" --network "$network" "${ids[device]}" "$@"
}

# Verify the same inputs for direct Compose builds and launcher builds.
# Pin one-shot runs to the immutable ID, even if the tag changes later.
image_id() {
    local id actual
    id=$(docker image inspect --format '{{.Id}}' "$1" 2>/dev/null) || return 1
    actual=$(docker run "${isolated[@]}" --network none --entrypoint /bin/cat "$id" /opt/cyclo/image-key) || return 1
    [[ $actual == "$2" ]] || return 1
    echo "$id"
}

declare -A services=([dev]=cyclo_firmware [device]=cyclo_firmware_device)
declare -A tags keys ids
targets=()
if [[ $action != device ]]; then targets+=(dev); fi
if $want_device; then targets+=(device); fi
build_services=()
for target in "${targets[@]}"; do
    tags[$target]=$(compose config --images "${services[$target]}")
    keys[$target]=$(./docker/image-key.sh "$platform" "$target")
    if [[ $action != build ]] && ids[$target]=$(image_id "${tags[$target]}" "${keys[$target]}"); then
        continue
    fi
    if [[ $action == doctor || $action == device ]]; then
        hint="./docker/container.sh setup"
        if $want_device; then hint+=" --device"; fi
        fail "${tags[$target]} is missing or stale. Run $hint"
    fi
    echo "Building ${tags[$target]}" >&2
    build_services+=("${services[$target]}")
done
if (( ${#build_services[@]} )); then
    DOCKER_BUILDKIT=1 compose build "${build_services[@]}" >&2
    for target in "${targets[@]}"; do
        [[ -z ${ids[$target]:-} ]] || continue
        ids[$target]=$(image_id "${tags[$target]}" "${keys[$target]}") ||
            fail "check the local build of ${tags[$target]}"
    done
fi

case "$action" in
    build) ;;
    device) run_device "$@" ;;
    setup|doctor)
        [[ -w . && -w tools/sdk ]] || fail "check output permissions for $PWD and tools/sdk"
        while (( $# )); do
            [[ $1 == --usb ]] || fail "expected --usb PATH after doctor --device"
            path=$(endpoint "${2:-}")
            echo "$path host read/write access OK"
            shift 2
        done
        check_image dev ""
        if $want_device; then check_image device " --device"; fi ;;
    start|enter)
        # Docker would otherwise create missing mount points as root.
        for dir in tools/sdk/node_modules tools/sdk/dist; do
            [[ ! -L $dir ]] || fail "$dir is a symlink, use a clean checkout"
            mkdir -p "$dir"
        done
        compose up -d --no-build --pull never --wait --wait-timeout 45 cyclo_firmware >&2
        [[ $(docker container inspect --format '{{.Image}}' "$project") == "${ids[dev]}" ]] ||
            fail "unexpected image for $project, check the local build"
        if [[ $action == enter ]]; then
            if (( $# == 0 )); then set -- bash; fi
            if [[ -t 0 && -t 1 ]]; then compose exec cyclo_firmware "$@"
            else compose exec -T cyclo_firmware "$@"
            fi
        fi ;;
esac
