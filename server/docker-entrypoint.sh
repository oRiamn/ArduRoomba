#!/bin/sh
# The /data volume may have been created by another image (other owner): make it
# writable for the unprivileged "node" user, then drop root privileges.
# The (potentially slow, recursive) chown only runs when the owner is wrong.
set -e
DIR="$(dirname "${ROOMBA_DATA_FILE:-/data/state.json}")"
mkdir -p "$DIR"
if [ "$(stat -c %u "$DIR")" != "$(id -u node)" ]; then
    chown -R node:node "$DIR"
fi
exec su-exec node "$@"
