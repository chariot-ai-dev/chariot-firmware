#!/usr/bin/env bash
# Fetch the inputs in inputs.lock into a work directory and check every one of them.
#   fetch.sh WORKDIR                          clone what is missing, then check everything
#   fetch.sh --check WORKDIR                  check only; uses no network (build.sh runs this)
#   fetch.sh --image-archive FILE WORKDIR     also load the build container from a `docker save` archive
# Any mismatch is an error. Nothing that is already present is changed or repaired.
set -euo pipefail
here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
lock=$here/inputs.lock
export GIT_OPTIONAL_LOCKS=0 GIT_TERMINAL_PROMPT=0
die() { echo "fetch: $*" >&2; exit 1; }

check_only=0 archive=
while [ $# -gt 0 ]; do
    case $1 in
    --check) check_only=1; shift ;;
    --image-archive) archive=${2:?--image-archive needs a file}; shift 2 ;;
    -*) die "unknown option $1" ;;
    *) break ;;
    esac
done
[ $# = 1 ] || { sed -n 2,6p "$0" >&2; exit 2; }
[ "$check_only" = 1 ] || mkdir -p "$1"
work=$(cd "$1" && pwd)

if [ "$check_only" = 0 ]; then
    while IFS=$'\t' read -r kind path url id depth; do
        case $kind in
        git)
            dir=$work/$path
            [ -e "$dir/.git" ] && continue
            echo "fetch: $path"
            git init -q "$dir"
            git -C "$dir" fetch -q --no-tags --depth "$depth" "$url" "$id"
            git -C "$dir" -c advice.detachedHead=false checkout -q "$id" ;;
        tag)
            git -C "$work/$path" rev-parse -q --verify "refs/tags/$id" >/dev/null && continue
            git -C "$work/$path" fetch -q --no-tags --depth 1 "$url" "refs/tags/$id:refs/tags/$id" ;;
        esac
    done < <(grep -v '^#' "$lock")
    # What `west init -l` would write; the build finds its modules through ZEPHYR_MODULES, not through west.
    mkdir -p "$work/ws/.west"
    printf '[manifest]\npath = zephyr\nfile = west.yml\n\n[zephyr]\nbase = zephyr\n' > "$work/ws/.west/config"
    [ -z "$archive" ] || docker load -q -i "$archive"
fi

n=0
while IFS=$'\t' read -r kind path url id extra; do
    n=$((n + 1))
    dir=$work/$path
    case $kind in
    git)
        # Without this test git would answer for the parent repository.
        [ -e "$dir/.git" ] || die "$path is missing"
        got=$(git -C "$dir" rev-parse HEAD)
        [ "$got" = "$id" ] || die "$path is at $got, the lock says $id"
        [ -z "$(git -C "$dir" status --porcelain)" ] || die "$path has local changes"
        extra_files=$(git -C "$dir" ls-files --others --ignored --exclude-standard --directory)
        [ -z "$extra_files" ] || die "$path has files git ignores: $extra_files"
        case $path in
        ardupilot/modules/mavlink/pymavlink) super=ardupilot/modules/mavlink ;;
        ardupilot/modules/*) super=ardupilot ;;
        *) super= ;;
        esac
        if [ -n "$super" ]; then
            link=$(git -C "$work/$super" rev-parse "HEAD:${path#"$super"/}")
            [ "$link" = "$id" ] || die "$path: the gitlink in $super is $link, the lock says $id"
        fi
        case $path in
        ws/modules/*)
            rev=$(awk -v want="${path#ws/}" '
                /^    - name:/ { p = r = "" }
                /^      path:/ { p = $2 }
                /^      revision:/ { r = $2 }
                p == want && r != "" { print r; exit }' "$work/ws/zephyr/west.yml")
            [ "$rev" = "$id" ] || die "$path: west.yml names ${rev:-nothing}, the lock says $id" ;;
        esac ;;
    tag)
        got=$(git -C "$dir" rev-parse -q --verify "refs/tags/$id") || die "$path has no tag $id"
        [ "$got" = "$extra" ] || die "$path: tag $id is $got, the lock says $extra" ;;
    image)
        got=$(docker image inspect -f '{{.Id}}' "$path" 2>/dev/null) ||
            die "container image $path is not loaded (see --image-archive)"
        # The id is the config digest or, with docker's containerd store, the index digest.
        [ "$got" = "$url" ] || [ "$got" = "$id" ] || die "image $path is $got, the lock says $url" ;;
    *) die "inputs.lock: unknown kind '$kind'" ;;
    esac
done < <(grep -v '^#' "$lock")

[ -z "$(ls -A "$work/ardupilot/modules/zephyr" 2>/dev/null)" ] ||
    die "ardupilot/modules/zephyr is populated. It is the wrong Zephyr; empty it"
echo "fetch: $n inputs match inputs.lock"
