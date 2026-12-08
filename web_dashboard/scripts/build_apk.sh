#!/usr/bin/env bash
# Build the debug APK. The Android SDK licences must already be accepted:
#   ~/Android/Sdk/cmdline-tools/latest/bin/sdkmanager --licenses
set -e
APP_DIR="$(cd "$(dirname "$0")/.." && pwd)"
export ANDROID_HOME="${ANDROID_HOME:-$HOME/Android/Sdk}"

cd "$APP_DIR"
npm run android:sync
cd android
./gradlew assembleDebug
cp app/build/outputs/apk/debug/app-debug.apk "$APP_DIR/optimus.apk"
echo "APK ready: $APP_DIR/optimus.apk"
