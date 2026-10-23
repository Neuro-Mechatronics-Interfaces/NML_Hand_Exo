# Exo Remote Android App

Exo Remote is the Android operator console for the NML Hand Exoskeleton. The
app is locked to landscape orientation and communicates with the HC-05
Bluetooth serial module using classic Bluetooth RFCOMM/SPP.

## Open in Android Studio

Open this directory as the Android Studio project:

```text
C:\MyRepos\Python\NML_Hand_Exo\src\android
```

The project is configured to use the project-local Gradle JDK selection:

- `.idea/gradle.xml` selects `GRADLE_LOCAL_JAVA_HOME`.
- `.gradle/config.properties` points to the installed Microsoft JDK 21.
- The selected JDK must contain `bin\jlink.exe`.

If the JDK path differs on another machine, update `.gradle/config.properties`
or choose another Gradle JDK in Android Studio under **Settings → Build,
Execution, Deployment → Build Tools → Gradle**.

## Build

From this directory:

```powershell
.\gradlew.bat assembleDebug
.\gradlew.bat testDebugUnitTest
.\gradlew.bat assembleRelease
```

The release build currently produces an unsigned APK:

```text
app\build\outputs\apk\release\app-release-unsigned.apk
```

Use the debug build for direct development installation unless a release
keystore is configured.

## Bluetooth setup

1. Pair the HC-05 module in Android system Bluetooth settings.
2. Open Exo Remote and choose the paired device from the device indicator.
3. Grant Bluetooth permissions when requested.
4. On successful RFCOMM connection, the app sends `remote:open` and the OLED
   should display the remote menu.
5. Disconnect from the device indicator to return to preview-only behavior.

The app closes the Bluetooth socket when the activity is destroyed. Before a
successful connection, controls show the command that would be sent without
transmitting it.

## Screens

- **Remote** — D-pad, SELECT, START, A/Confirm, and B/Back controls.
- **Serial terminal** — raw ASCII command entry plus received firmware replies.
- **Joint pose** — staged sliders that send
  `set_finger_angles:<thumb>:<index>:<middle>:<ring>:<pinky>:<wrist>`.

Joint slider values use the firmware gesture convention:

```text
-100 = extend
   0 = rest
+100 = flex
```

## Protocol boundary

The HC-05 path is newline-framed ASCII at 57600 baud. The Android app sends a
command followed by `\\n`; firmware replies are semicolon-terminated frames,
for example:

```text
OK: remote menu opened;\r\n
```

`EXO_USB_PROTOCOL=2` selects protobuf-v2 for the OpenRB USB CDC transport. It
does not change the HC-05 Bluetooth command path.

## Firmware build

Build and upload the matching opt-in firmware from the repository root:

```powershell
arduino-cli compile --upload -p %COM% `
  --fqbn OpenRB-150:samd:OpenRB-150 `
  --build-property "compiler.cpp.extra_flags=-DEXO_USB_PROTOCOL=2 -DEXO_REMOTE_ENABLED=1" `
  src/cpp/nml_hand_exo
```

`EXO_REMOTE_ENABLED=1` enables the OLED remote state machine. Without it,
remote commands are rejected and the normal OLED state renderer remains active.

See [`docs/exo_remote_control.md`](../../docs/exo_remote_control.md) for the
firmware command contract and OLED state diagram.
