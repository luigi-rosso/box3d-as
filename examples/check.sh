#!/bin/bash
# Runs every example through examples/tests.as with rive --test, in a project copy that holds lib/ beside
# examples/, since rive-cli resolves imports only inside the project.
#   examples/check.sh          interpreted
#   examples/check.sh --aot    compiled ahead of time, with RIVE_WAMRC
# RIVE picks the CLI; any other arguments go to it. Fails too where the lib falls back from rasc's typing rules.
here="$(cd "$(dirname "$0")" && pwd)"
RIVE=${RIVE:-$HOME/Projects/rive-master/packages/rive-cli/out/release/rive}
project=$(mktemp -d)
log=$(mktemp)
trap 'rm -rf "$project" "$log"' EXIT

mkdir -p "$project/examples"
rsync -a --exclude=scene.rml "$here/../lib/" "$project/lib/"
cp "$here"/*.as "$project/examples/"
cat > "$project/rive.yaml" << 'EOF'
name: box3d_examples
scripting: wasm
EOF

perl -e 'alarm shift; exec @ARGV' 600 "$RIVE" "$project" --test "$@" > "$log" 2>&1
status=$?
grep -v "warning" "$log"
# One W3022 in lib/ compiles an importing project's own integer math the old way too
if grep "W3022" "$log"; then
	status=1
fi
exit $status
