#!/bin/sh
# Copyright (c) 2026 Yet Another Software Suite
# SPDX-License-Identifier: LGPL-3.0-or-later
#
# Runs the Gradle build in vendordep/ from the repository root, for example: ./gradlew check

set -eu

root=$(CDPATH='' cd -- "$(dirname -- "$0")" && pwd)
exec sh "$root/vendordep/gradlew" -p "$root/vendordep" "$@"
