#!/usr/bin/env bash
# Log in to the Puncture QNX guest (QEMU must be running: ./run.sh).
cd "$(dirname "$0")"
exec ssh -p 2222 -i "$HOME/.ssh/id_ed25519_qnx" -o IdentitiesOnly=yes -o UserKnownHostsFile="$PWD/known_hosts" root@127.0.0.1 "$@"
