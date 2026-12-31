#!/usr/bin/env bash
# Bump all 3 Verge manifests atomically, commit if changed, and create an annotated v<version> tag.
#
# Usage:
#   ./scripts/release.sh 0.2.0           # bump (if needed) & create local annotated tag v0.2.0
#   ./scripts/release.sh 0.2.0 --push    # also push main and tag v0.2.0 to origin
#   ./scripts/release.sh 0.2.1 --dry-run # preview without editing files or tagging

set -euo pipefail

usage() {
  echo "Usage: $0 <version> [--push] [--dry-run]" >&2
  echo "  Example: $0 0.2.0 --push" >&2
  exit 2
}

[[ $# -ge 1 ]] || usage

VERSION="${1#v}"
shift
PUSH=false
DRY_RUN=false

for arg in "$@"; do
  case "$arg" in
    --push) PUSH=true ;;
    --dry-run) DRY_RUN=true ;;
    -h|--help) usage ;;
    *) echo "Unknown flag: $arg" >&2; usage ;;
  esac
done

if [[ ! "$VERSION" =~ ^[0-9]+\.[0-9]+\.[0-9]+([.-][0-9A-Za-z.-]+)?$ ]]; then
  echo "ERROR: Invalid version '$VERSION' (expected e.g. 0.2.0 or 0.3.0-rc.1)" >&2
  exit 1
fi

TAG="v${VERSION}"
REPO_ROOT="$(git rev-parse --show-toplevel)"
cd "$REPO_ROOT"

if ! git diff --quiet || ! git diff --cached --quiet; then
  echo "ERROR: Tracked files have uncommitted changes. Commit or stash them first." >&2
  exit 1
fi

if git rev-parse "$TAG" >/dev/null 2>&1; then
  echo "ERROR: Tag '$TAG' already exists locally." >&2
  exit 1
fi

if git ls-remote --exit-code --tags origin "refs/tags/${TAG}" >/dev/null 2>&1; then
  echo "ERROR: Tag '$TAG' already exists on origin." >&2
  exit 1
fi

MANIFESTS=(
  "Cargo.toml"
  "crates/verge-py/Cargo.toml"
  "crates/verge-py/pyproject.toml"
)
PLUGIN_FILE="integrations/orcaslicer/verge_orca_plugin.py"

python3 - "$VERSION" "$DRY_RUN" "$PLUGIN_FILE" "${MANIFESTS[@]}" <<'PY'
import pathlib, re, sys, tomllib

target = sys.argv[1]
dry_run = sys.argv[2] == "true"
plugin_path = pathlib.Path(sys.argv[3])
paths = sys.argv[4:]

changed = []
for p_str in paths:
    p = pathlib.Path(p_str)
    text = p.read_text(encoding="utf-8")
    data = tomllib.loads(text)
    section = "project" if p_str.endswith("pyproject.toml") else "package"
    current = data[section]["version"]
    if current == target:
        print(f"  {p_str}: already {target}")
        continue
    new_text, count = re.subn(
        r'(?m)^version\s*=\s*"[^"]+"',
        f'version = "{target}"',
        text,
        count=1,
    )
    if count != 1:
        raise SystemExit(f"ERROR: Could not locate version field in {p_str}")
    # Verify resulting TOML parses cleanly and has the exact version
    parsed = tomllib.loads(new_text)
    assert parsed[section]["version"] == target, f"Mismatch after edit in {p_str}"
    print(f"  {p_str}: {current} -> {target}")
    if not dry_run:
        p.write_text(new_text, encoding="utf-8")
    changed.append(p_str)

if plugin_path.is_file():
    ptext = plugin_path.read_text(encoding="utf-8")
    updated = re.sub(
        r'(?m)^# version = "[^"]+"',
        f'# version = "{target}"',
        ptext,
        count=1,
    )
    updated = re.sub(
        r'verge-3d>=[0-9]+\.[0-9]+\.[0-9]+(?:[.-][0-9A-Za-z.-]+)?',
        f'verge-3d>={target}',
        updated,
    )
    if updated != ptext:
        print(f"  {plugin_path}: synced plugin version & verge-3d>={target}")
        if not dry_run:
            plugin_path.write_text(updated, encoding="utf-8")
        changed.append(str(plugin_path))
    else:
        print(f"  {plugin_path}: already {target}")

if dry_run:
    print(f"[dry-run] Would tag {target} (changed {len(changed)} file(s))")
PY

if [[ "$DRY_RUN" == "true" ]]; then
  exit 0
fi

if ! git diff --quiet -- "${MANIFESTS[@]}" "$PLUGIN_FILE"; then
  git add "${MANIFESTS[@]}" "$PLUGIN_FILE"
  git commit -m "release: ${TAG}"
fi

git tag -a "${TAG}" -m "Verge ${TAG}"
echo "Created annotated tag ${TAG} at $(git rev-parse --short HEAD)."

if [[ "$PUSH" == "true" ]]; then
  BRANCH="$(git rev-parse --abbrev-ref HEAD)"
  git push origin "${BRANCH}" "${TAG}"
  echo "Pushed ${BRANCH} and ${TAG} to origin."
else
  echo "Run to publish: git push origin $(git rev-parse --abbrev-ref HEAD) ${TAG}"
fi
