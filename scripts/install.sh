#!/bin/sh
set -eu

REPO="jshph/verge"
BIN_NAME="verge"
INSTALL_DIR="${VERGE_INSTALL_DIR:-${HOME}/.local/bin}"
REQUESTED_VERSION="${VERGE_VERSION:-latest}"

log() {
    printf '%s\n' "$*"
}

err() {
    printf 'error: %s\n' "$*" >&2
    exit 1
}

need_cmd() {
    if ! command -v "$1" >/dev/null 2>&1; then
        err "required command not found: $1"
    fi
}

resolve_version() {
    if [ "$REQUESTED_VERSION" = "latest" ]; then
        effective_url=$(curl -fsSLI -o /dev/null -w '%{url_effective}' "https://github.com/${REPO}/releases/latest") ||
            err "failed to resolve latest release from GitHub"
        tag="${effective_url##*/}"
        if [ -z "$tag" ] || [ "$tag" = "latest" ] || [ "$tag" = "releases" ]; then
            err "could not determine latest release tag from ${effective_url}"
        fi
        printf '%s' "$tag"
    else
        case "$REQUESTED_VERSION" in
            v*) printf '%s' "$REQUESTED_VERSION" ;;
            *)  printf 'v%s' "$REQUESTED_VERSION" ;;
        esac
    fi
}

detect_target() {
    os=$(uname -s)
    arch=$(uname -m)

    case "$os" in
        Linux)
            case "$arch" in
                x86_64|amd64)   printf 'x86_64-unknown-linux-gnu' ;;
                aarch64|arm64)  printf 'aarch64-unknown-linux-gnu' ;;
                *) err "unsupported Linux architecture: ${arch}" ;;
            esac
            ;;
        Darwin)
            if [ "$arch" = "x86_64" ]; then
                if [ "$(sysctl -n sysctl.proc_translated 2>/dev/null || echo 0)" = "1" ]; then
                    arch="arm64"
                fi
            fi
            case "$arch" in
                x86_64|amd64)   printf 'x86_64-apple-darwin' ;;
                aarch64|arm64)  printf 'aarch64-apple-darwin' ;;
                *) err "unsupported macOS architecture: ${arch}" ;;
            esac
            ;;
        *)
            err "unsupported operating system: ${os} (use install.ps1 on Windows)"
            ;;
    esac
}

sha256_file() {
    file="$1"
    if command -v sha256sum >/dev/null 2>&1; then
        sha256sum "$file" | awk '{print $1}'
    elif command -v shasum >/dev/null 2>&1; then
        shasum -a 256 "$file" | awk '{print $1}'
    elif command -v openssl >/dev/null 2>&1; then
        openssl dgst -sha256 "$file" | awk '{print $NF}'
    else
        err "no SHA256 tool found (expected sha256sum, shasum, or openssl)"
    fi
}

main() {
    need_cmd curl
    need_cmd tar
    need_cmd awk
    need_cmd mktemp

    tag=$(resolve_version)
    target=$(detect_target)
    archive="${BIN_NAME}-${tag}-${target}.tar.gz"
    base_url="https://github.com/${REPO}/releases/download/${tag}"

    tmpdir=$(mktemp -d 2>/dev/null || mktemp -d -t verge-install)
    trap 'rm -rf "$tmpdir"' EXIT INT TERM

    log "Installing ${BIN_NAME} ${tag} (${target})..."

    curl -fsSL "${base_url}/${archive}" -o "${tmpdir}/${archive}" ||
        err "failed to download ${base_url}/${archive}"
    curl -fsSL "${base_url}/SHA256SUMS.txt" -o "${tmpdir}/SHA256SUMS.txt" ||
        err "failed to download ${base_url}/SHA256SUMS.txt"

    expected_sha=$(awk -v f="$archive" '{ gsub(/\r/, ""); if ($2 == f) { print $1; exit } }' "${tmpdir}/SHA256SUMS.txt")
    if [ -z "$expected_sha" ]; then
        err "checksum for ${archive} not found in SHA256SUMS.txt"
    fi

    actual_sha=$(sha256_file "${tmpdir}/${archive}")
    if [ "$actual_sha" != "$expected_sha" ]; then
        err "SHA256 mismatch for ${archive}: expected ${expected_sha}, got ${actual_sha}"
    fi
    log "Verified SHA256 checksum."

    tar -xzf "${tmpdir}/${archive}" -C "$tmpdir"

    extracted_bin=""
    if [ -f "${tmpdir}/${BIN_NAME}-${tag}-${target}/${BIN_NAME}" ]; then
        extracted_bin="${tmpdir}/${BIN_NAME}-${tag}-${target}/${BIN_NAME}"
    elif [ -f "${tmpdir}/${BIN_NAME}" ]; then
        extracted_bin="${tmpdir}/${BIN_NAME}"
    else
        err "could not locate ${BIN_NAME} binary inside ${archive}"
    fi

    mkdir -p "$INSTALL_DIR"
    cp "$extracted_bin" "${INSTALL_DIR}/${BIN_NAME}"
    chmod 0755 "${INSTALL_DIR}/${BIN_NAME}"

    if [ "$(uname -s)" = "Darwin" ] && command -v xattr >/dev/null 2>&1; then
        xattr -d com.apple.quarantine "${INSTALL_DIR}/${BIN_NAME}" 2>/dev/null || true
    fi

    log "Installed ${BIN_NAME} to ${INSTALL_DIR}/${BIN_NAME}"
    "${INSTALL_DIR}/${BIN_NAME}" --version

    case ":${PATH}:" in
        *":${INSTALL_DIR}:"*) ;;
        *)
            log ""
            log "Note: ${INSTALL_DIR} is not on your PATH."
            log "Add it to your shell profile (~/.zshrc, ~/.bashrc, or ~/.profile):"
            log "  export PATH=\"${INSTALL_DIR}:\$PATH\""
            ;;
    esac
}

main "$@"
