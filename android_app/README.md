# lite_record Android app

A small phone app for running a lite_record recorder.

- **Find it:** a Bluetooth scan for the recorder's service. It reads each device's device characteristic and lists the ones whose `app` is `lite_record`. Other devices show greyed out.
- **Connect:** tap a recorder. The app reads its Wi-Fi Direct characteristic and joins that group as a P2P client. The phone's own Wi-Fi and mobile data stay up. Then it talks to `http://host:port`.
- **Or by address:** type `IP:8099` for a recorder on the same network. From an emulator, use `10.0.2.2:8099` to reach the Mac.
- **Control:** a big Start/Stop button with the elapsed time, each sensor's state from `/api/status`, and recent recordings. A **Web UI** tab opens the full lite_record page in a WebView.
- **Operator password:** the app asks for it when the recorder says one is needed. It is remembered per `machine_id`, and the Web UI tab gets it too.

Plain Kotlin on the Android framework (no AndroidX, no Compose), so the release APK stays well under 1 MB.

## Build

From the repo root:

```sh
nix develop ./android_app -c ./android_app/build_apk.sh            # minified release APK, signed with the local debug key
nix develop ./android_app -c ./android_app/build_apk.sh --debug    # debug APK
```

The output is `android_app/app/build/outputs/apk/release/app-release.apk` (or `debug/app-debug.apk`).

## Try it on an emulator

```sh
lite_record --port 8099 --record-dir /tmp/rec      # on the Mac; no sensors needed
adb install -r android_app/app/build/outputs/apk/release/app-release.apk
```

Then connect by address to `10.0.2.2:8099`. The emulator has no Bluetooth or Wi-Fi Direct, so only the address path can be tested there.
