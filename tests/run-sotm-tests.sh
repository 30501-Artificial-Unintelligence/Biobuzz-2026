#!/usr/bin/env bash
set -eu
cd "$(dirname "$0")/.."
out_dir=$(mktemp -d)
trap 'rm -rf "$out_dir"' EXIT
java -m jdk.compiler/com.sun.tools.javac.Main -source 8 -target 8 -Xlint:-options -d "$out_dir" \
  TeamCode/src/main/java/org/firstinspires/ftc/teamcode/utils/SOTMMath.java \
  tests/SOTMMathTest.java
java -cp "$out_dir" SOTMMathTest
