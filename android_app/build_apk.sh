#!/usr/bin/env bash
# Builds the APK (run inside `nix develop ./android_app`): a minified release APK signed with the local debug key by default, `--debug` for a debug one
set -euo pipefail
cd "$(dirname "$0")"
case "${1:-}" in
    --debug)
        shift
        ./gradlew --build-cache assembleDebug "$@"
        echo "APK: $(pwd)/app/build/outputs/apk/debug/app-debug.apk"
        ;;
    *)
        ./gradlew --build-cache assembleRelease "$@"
        echo "APK: $(pwd)/app/build/outputs/apk/release/app-release.apk"
        ;;
esac
