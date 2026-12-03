#!/usr/bin/env bash
# Runs every tools/bench.py rung at workers 1 and 8 with per-tick hash logs.
#   ladder.sh <lpf_bench> <outdir> [runner prefix, e.g. box64 or arch -x86_64]
# A rung is rung:scene:period[:script]; its script is found beside this file (scripts/, copied there for the emulated
# legs) or else at the repo root two levels up (.github/determinism/ in a checkout).
# Writes <outdir>/hashes.txt ("rung workers hash solverHash exit"), <outdir>/ticks/<rung>.w<N>.txt and the bench output.
bench="$1"
out="$2"
shift 2
here=$(cd "$(dirname "$0")" && pwd)
root="$here"
[ -d "$here/scripts" ] || root="$here/../.."
mkdir -p "$out/ticks"
: > "$out/hashes.txt"
for spec in walls:walls:12 town:town:12 pile:pile:12 lumber:lumber:12 tower:tower:12 ruins:ruins:12 yard:yard:12 \
	keep:keep:12 barrage:town:3 siege:keep:4 track:track:30 mech:mech:30 cuts:lumber:0:scripts/lumber_cuts.txt \
	overpass:overpass:0; do
	IFS=: read -r rung scene period script <<< "$spec"
	extra=()
	[ -n "$script" ] && extra=(--script "$root/$script")
	start=$(date +%s)
	"$@" "$bench" --scene "$scene" --workers 1,8 --ticks 600 --period "$period" "${extra[@]}" --json "$out/$rung.json" \
		--hash-log "$out/ticks/$rung" > "$out/$rung.txt" 2>&1
	code=$?
	secs=$(( $(date +%s) - start ))
	if [ -f "$out/$rung.json" ]; then
		grep -oE '"workers": [0-9]+|"hash": "[0-9a-f]+"|"solverHash": "[0-9a-f]+"' "$out/$rung.json" | sed 's/.*: //; s/"//g' |
			paste -d' ' - - - | while read -r w h s; do echo "$rung $w $h $s exit=$code secs=$secs"; done >> "$out/hashes.txt"
	else
		echo "$rung - - - exit=$code secs=$secs" >> "$out/hashes.txt"
	fi
	echo "$rung: exit $code in ${secs}s"
done
# The integer core's helper battery and contact rows (lpf_bench --battery): a row "battery 1 <helpers> <rows>"
start=$(date +%s)
"$@" "$bench" --battery > "$out/battery.txt" 2>&1
code=$?
all=$(sed -n 's/^battery all \([0-9a-f]*\).*/\1/p' "$out/battery.txt")
rows=$(sed -n 's/^battery rows \([0-9a-f]*\).*/\1/p' "$out/battery.txt")
echo "battery 1 ${all:--} ${rows:--} exit=$code secs=$(( $(date +%s) - start ))" >> "$out/hashes.txt"
echo "battery: exit $code"
# The integer core's scenes at 1 worker (lpf_bench --iscene; exit 2 when 8 workers differ): a row
# "iscene 1 <stack10> <pile200> <seam> <rocks> <joints> <car>"
start=$(date +%s)
"$@" "$bench" --iscene > "$out/iscene.txt" 2>&1
code=$?
scenes=$(sed -n 's/^iscene \(\([0-9a-f]\{16\} \)\{5\}[0-9a-f]\{16\}\)$/\1/p' "$out/iscene.txt")
echo "iscene 1 ${scenes:-- - - - - -} exit=$code secs=$(( $(date +%s) - start ))" >> "$out/hashes.txt"
echo "iscene: exit $code"
cat "$out/hashes.txt"
