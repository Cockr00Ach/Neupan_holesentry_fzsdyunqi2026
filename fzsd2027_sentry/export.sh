#!/usr/bin/env bash
set -eo pipefail
SENTRY_ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
SENTRY_NAME=$(basename "$SENTRY_ROOT")
cd "$SENTRY_ROOT/.."
tar -czf "$SENTRY_NAME.tar.gz" \
    --exclude="$SENTRY_NAME/build" --exclude="$SENTRY_NAME/install" \
    --exclude="$SENTRY_NAME/log" --exclude="$SENTRY_NAME/run" \
    --exclude="$SENTRY_NAME/recordings" \
    --exclude="$SENTRY_NAME/src/tj_vision.tar.xz" \
    --exclude="$SENTRY_NAME/.venv" --exclude="$SENTRY_NAME/.native_build.json" \
    --exclude="$SENTRY_NAME/app/.cache" --exclude='*/__pycache__' \
    --exclude='*/.pytest_cache' --exclude='*.pyc' --exclude='*.egg-info' \
    --exclude='*/.git' --exclude='*/._*' "$SENTRY_NAME"
sha256sum "$SENTRY_NAME.tar.gz" > "$SENTRY_NAME.tar.gz.sha256"
ls -lh "$SENTRY_NAME.tar.gz" "$SENTRY_NAME.tar.gz.sha256"

