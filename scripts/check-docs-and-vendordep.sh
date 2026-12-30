#!/bin/sh
# Copyright (c) 2026 Yet Another Software Suite
# SPDX-License-Identifier: LGPL-3.0-or-later
#
# Checks the docs, the READMEs, Java source text, diagrams and vendordep files for mistakes that no
# compiler catches.
# Prints every problem and exits non-zero if there is one. Needs only POSIX tools and git.
#
# Usage: sh scripts/check-docs-and-vendordep.sh

set -eu

root=$(CDPATH='' cd -- "$(dirname -- "$0")/.." && pwd)
cd "$root"

EXPECTED_WPILIB="2027.1-1"
VENDORDEP_TEMPLATE="vendordep/yacsim.json"
VENDORDEP_SCRIPT="vendordep/vendordepJson.gradle"
YAMS_VENDORDEP="vendordep/vendordeps/yams_commands3.json"
MAX_TUTORIAL_WORDS=1200

work=$(mktemp -d "${TMPDIR:-/tmp}/yacs-docs-check.XXXXXX")
trap 'rm -rf "$work"' EXIT
trap 'exit 1' HUP INT TERM
problems="$work/problems"
: >"$problems"

# Copies "file:line:text" matches from stdin to the problem list under one heading.
report() {
  cat >"$work/matches"
  if [ -s "$work/matches" ]; then
    printf '\n%s\n' "$1" >>"$problems"
    sed 's/^/  /' "$work/matches" >>"$problems"
  fi
}

# grep exits 1 when nothing matches, which is the good case here. Real errors still stop the script.
# /dev/null makes grep print the file name even for a single file.
search() {
  pattern=$1
  list=$2
  while IFS= read -r file; do
    status=0
    LC_ALL=C grep -nE -e "$pattern" -- "$file" /dev/null || status=$?
    [ "$status" -le 1 ] || exit "$status"
  done <"$list"
}

{
  find . -maxdepth 1 -type f -name '*.md' | sed 's|^\./||' | sort
  find examples tools vendordep .github \( -name build -o -name .gradle \) -prune \
    -o -type f -name '*.md' -print | sort
  find docs -type f -name '*.md' | sort
} >"$work/markdown"
find yacsim/java vendordep/src examples/*/*/src -type f \( -name '*.java' -o -name '*.html' \) |
  sort >"$work/java"
find docs .github -type f \( -name '*.yaml' -o -name '*.yml' \) | sort >"$work/yaml"
find docs/.gitbook/assets -type f -name '*.svg' | sort >"$work/svg-masters"
find docs/*/.gitbook/assets -type f -name '*.svg' | sort >"$work/svg-copies"
find docs/documentation/tutorials -type f -name '*.md' | sort >"$work/tutorials"
find vendordep/vendordeps examples/*/*/vendordeps -type f -name '*.json' | sort >"$work/vendordeps"
echo "$VENDORDEP_TEMPLATE" >>"$work/vendordeps"
cat "$work/svg-masters" "$work/svg-copies" >"$work/svg"
cat "$work/markdown" "$work/java" "$work/yaml" "$work/svg" >"$work/ascii-files"

# An empty list would make every check below pass without looking at anything.
for list in markdown java yaml svg-masters tutorials vendordeps; do
  if [ "$(wc -l <"$work/$list")" -lt 2 ]; then
    echo "No files found for the $list check. Was the repository layout changed?" >&2
    exit 1
  fi
done

# a) 7-bit ASCII only.
non_ascii=$(printf '[^\001-\177]')
search "$non_ascii" "$work/ascii-files" >"$work/found"
report "Non-ASCII characters (use plain quotes, hyphens and 'deg'):" <"$work/found"

# b) 2027 names: SystemCore and first.robot. The Java code of the examples may use its own package.
cat "$work/markdown" "$work/java" >"$work/wording-files"
search '[Rr][Oo][Bb][Oo][Rr][Ii][Oo]|(^|[^A-Za-z0-9_])RIO([^A-Za-z0-9_]|$)' \
  "$work/wording-files" >"$work/found"
report "Old controller name (write SystemCore):" <"$work/found"
search 'frc\.robot' "$work/markdown" >"$work/found"
report "Old robot package (write first.robot):" <"$work/found"

# c) Every vendordep has the WPILib version that GradleRIO accepts, under the 2027 key.
search '"(frcYear|wpilibYear)"' "$work/vendordeps" >"$work/found"
report "The WPILib 2027 vendordep key is wpilibVersion, not frcYear or wpilibYear:" <"$work/found"
while IFS= read -r file; do
  grep -Eq "\"wpilibVersion\"[[:space:]]*:[[:space:]]*\"$EXPECTED_WPILIB\"" "$file" || echo "$file"
done <"$work/vendordeps" >"$work/found"
report "wpilibVersion is not $EXPECTED_WPILIB:" <"$work/found"

# A vendordep that asks for an ID nobody has makes every robot project fail to build.
yams_uuid=$(sed -n 's/.*"uuid"[^"]*"\([^"]*\)".*/\1/p' "$YAMS_VENDORDEP" | head -n 1)
if [ -z "$yams_uuid" ] || ! grep -qF "$yams_uuid" "$VENDORDEP_SCRIPT"; then
  echo "$VENDORDEP_SCRIPT: expected '$yams_uuid' from $YAMS_VENDORDEP" |
    report "The required YAMS ID does not match the YAMS vendordep:"
fi

# d) Balanced code fences, and no numbered headings inside GitBook steppers.
while IFS= read -r file; do
  awk '
    /^[ \t]*```/ { fences++; last = FNR; next }
    fences % 2 == 1 { next }
    /[{]% *stepper *%[}]/ { stepper = 1 }
    /[{]% *endstepper *%[}]/ { stepper = 0 }
    stepper && /^#+[ \t]+([Ss]tep[ \t]+[0-9]|[0-9]+[.):]([ \t]|$))/ {
      print "heading:" FILENAME ":" FNR ":" $0
    }
    END { if (fences % 2 == 1) print "fence:" FILENAME ":" last ": last code fence" }
  ' "$file"
done <"$work/markdown" >"$work/structure"
sed -n 's/^fence://p' "$work/structure" >"$work/found"
report "Odd number of code fences:" <"$work/found"
sed -n 's/^heading://p' "$work/structure" >"$work/found"
report "Numbered heading inside a stepper (GitBook numbers the steps):" <"$work/found"

# e) Every page is listed in the SUMMARY.md of its space.
for space in home documentation api-reference changelog; do
  summary="docs/$space/SUMMARY.md"
  if [ ! -f "$summary" ]; then
    echo "$summary"
    continue
  fi
  find "docs/$space" -type f -name '*.md' ! -name SUMMARY.md | sort | while IFS= read -r page; do
    grep -qF "](${page#"docs/$space/"})" "$summary" || echo "$page is not in $summary"
  done
done >"$work/found"
report "Page or summary missing:" <"$work/found"

# f) No personal machine names or sandbox paths. The brackets keep this file from matching itself.
status=0
git grep -nIE -e 'nmo[e]1' -e 'claude-sandbo[x]' -e '/home/claud[e]' -- . >"$work/found" || status=$?
if [ "$status" -gt 1 ]; then
  echo "git grep failed. Run this script inside a git checkout." >&2
  exit 1
fi
report "Personal or sandbox path in a tracked file:" <"$work/found"

# g) Relative links and images lead to a file. Code is skipped, and so are links to other sites.
while IFS= read -r file; do
  awk '
    function target(text) {
      sub(/^[^("]*[("]/, "", text)
      sub(/[)"].*$/, "", text)
      sub(/[ \t].*$/, "", text)
      sub(/#.*$/, "", text)
      if (text != "" && text !~ /^[A-Za-z][A-Za-z0-9+.-]*:/) {
        print FNR ":" text
      }
    }
    /^[ \t]*```/ { fenced = !fenced; next }
    fenced { next }
    {
      line = $0
      gsub(/`[^`]*`/, "", line)
      while (match(line, /\]\([^)]*\)|(src|href|url)="[^"]*"/)) {
        target(substr(line, RSTART, RLENGTH))
        line = substr(line, RSTART + RLENGTH)
      }
    }
  ' "$file" >"$work/targets"
  folder=$(dirname -- "$file")
  while IFS= read -r entry; do
    [ -e "$folder/${entry#*:}" ] || echo "$file:${entry%%:*}: ${entry#*:}"
  done <"$work/targets"
done <"$work/markdown" >"$work/found"
report "Link or image that does not exist:" <"$work/found"

# h) A tutorial fits into one sitting.
while IFS= read -r file; do
  words=$(wc -w <"$file" | tr -d ' ')
  [ "$words" -le "$MAX_TUTORIAL_WORDS" ] || echo "$file: $words words"
done <"$work/tutorials" >"$work/found"
report "Tutorial with more than $MAX_TUTORIAL_WORDS words (split it, or move details to a guide):" \
  <"$work/found"

# i) Diagrams work offline and cannot run code. The SVG namespace is a name, not a download.
while IFS= read -r file; do
  LC_ALL=C sed 's|"http://www\.w3\.org/2000/svg"|""|g' "$file" |
    LC_ALL=C grep -niE '<script|foreignObject|https?://' |
    sed "s|^|$file:|" || true
done <"$work/svg" >"$work/found"
report "SVG with a script, foreignObject or outside address:" <"$work/found"

# j) GitBook only sees the files inside a space, so spaces need their own copy of a diagram.
while IFS= read -r file; do
  master="docs/.gitbook/assets/$(basename -- "$file")"
  cmp -s "$master" "$file" || echo "$file differs from $master"
done <"$work/svg-copies" >"$work/found"
report "Diagram copy out of date (copy it from docs/.gitbook/assets again):" <"$work/found"

if [ -s "$problems" ]; then
  echo "Docs and vendordep check failed." >&2
  cat "$problems" >&2
  exit 1
fi
echo "Docs and vendordep check passed ($(wc -l <"$work/ascii-files" | tr -d ' ') files)."
