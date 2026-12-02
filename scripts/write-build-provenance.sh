#!/usr/bin/env bash
# Write a manifest describing the source checkout and build context.

set -Eeuo pipefail
shopt -s inherit_errexit 2>/dev/null || true

OUT="${1:-build-provenance.txt}"
REPO_ROOT="$(git rev-parse --show-toplevel 2>/dev/null || pwd -P)"
mkdir -p "$(dirname "$OUT")"

git_or_unknown() {
    git -C "$REPO_ROOT" "$@" 2>/dev/null || printf 'unknown\n'
}

build_time_utc() {
    if [[ -n "${BUILD_PROVENANCE_TIME_UTC:-}" ]]; then
        printf '%s\n' "$BUILD_PROVENANCE_TIME_UTC"
    else
        date -u '+%Y-%m-%dT%H:%M:%SZ'
    fi
}

build_context() {
    if [[ "${GITLAB_CI:-}" == "true" || -n "${CI_PIPELINE_ID:-}" ]]; then
        printf 'ci\n'
    else
        printf 'local\n'
    fi
}

git_dirty_state() {
    local status
    if ! status="$(git -C "$REPO_ROOT" status --porcelain --untracked-files=no --ignore-submodules=none 2>/dev/null)"; then
        printf 'unknown\n'
    elif [[ -n "$status" ]]; then
        printf 'true\n'
    else
        printf 'false\n'
    fi
}

write_submodules() {
    local raw
    if ! raw="$(git -C "$REPO_ROOT" submodule status --recursive 2>/dev/null)"; then
        printf 'unavailable\n'
        return
    fi
    if [[ -z "$raw" ]]; then
        printf 'none\n'
        return
    fi
    awk '
        NF >= 2 {
            state = substr($1, 1, 1)
            sha = $1
            if (state == " " || state == "-" || state == "+" || state == "U") {
                sha = substr($1, 2)
            } else {
                state = " "
            }
            printf "%s %s %s\n", $2, sha, state
        }
    ' <<<"$raw" | LC_ALL=C sort
}

tmp="$(mktemp)"
{
    printf 'format=rollio-build-provenance-v1\n'
    printf 'build_time_utc=%s\n' "$(build_time_utc)"
    printf 'build_type=%s\n' "${ROLLIO_BUILD_TYPE:-unknown}"
    printf 'build_context=%s\n' "$(build_context)"
    if [[ "$(build_context)" == "ci" && -n "${CI_COMMIT_TAG:-}" ]]; then
        printf 'ci_trigger_tag=%s\n' "$CI_COMMIT_TAG"
    fi
    printf 'repository_path=%s\n' "$REPO_ROOT"
    printf 'commit_sha=%s\n' "$(git_or_unknown rev-parse HEAD)"
    printf 'branch=%s\n' "${CI_COMMIT_BRANCH:-$(git_or_unknown branch --show-current)}"
    printf 'tag=%s\n' "${CI_COMMIT_TAG:-$(git_or_unknown describe --tags --exact-match HEAD)}"
    printf 'ref_name=%s\n' "${CI_COMMIT_REF_NAME:-$(git_or_unknown rev-parse --abbrev-ref HEAD)}"
    printf 'dirty=%s\n' "$(git_dirty_state)"
    printf '\n[submodules]\n'
    write_submodules
    printf '\n[ci]\n'
    for key in \
        GITLAB_CI \
        CI_PROJECT_PATH \
        CI_PROJECT_URL \
        CI_SERVER_URL \
        CI_PIPELINE_ID \
        CI_PIPELINE_IID \
        CI_PIPELINE_URL \
        CI_JOB_ID \
        CI_JOB_URL \
        CI_COMMIT_SHA \
        CI_COMMIT_BRANCH \
        CI_COMMIT_TAG \
        CI_COMMIT_REF_NAME; do
        if [[ -n "${!key:-}" ]]; then
            printf '%s=%s\n' "$key" "${!key}"
        fi
    done
} > "$tmp"
mv "$tmp" "$OUT"
