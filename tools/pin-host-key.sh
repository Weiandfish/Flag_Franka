#!/bin/sh
# Provide the ED25519 public host key from the NUC's local console or a verified channel.
set -eu
root=$(CDPATH= cd -- "$(dirname "$0")/.." && pwd -P)
[ "$#" = 1 ] || { echo "Usage: $0 /path/to/ssh_host_ed25519_key.pub" >&2; exit 2; }
[ ! -e "$root/nuc_known_hosts" ] || { echo 'A host identity is already configured. Inspect it before replacing it.' >&2; exit 1; }
ssh-keygen -l -f "$1" >&2
umask 077
tmp=$(mktemp "$root/.hostkey.XXXXXXXX")
trap 'rm -f "$tmp"' EXIT
awk 'NR==1 && $1=="ssh-ed25519" && NF>=2 { print "franka-control-nuc", $1, $2; ok=1 } END { exit !ok }' "$1" > "$tmp"
ln "$tmp" "$root/nuc_known_hosts"
