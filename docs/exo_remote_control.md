# Exo Remote control contract

The Android Exo Remote app sends commands framed as `;\n` over the paired
HC-05-compatible Bluetooth serial link. The firmware accepts this framing and
also accepts newline-only commands. The app is deliberately preview-only until
the RFCOMM socket is connected.

## Bluetooth messages

The firmware accepts these messages from the Bluetooth command path:

```text
remote:up
remote:down
remote:left
remote:right
remote:primary
remote:secondary
remote:start
remote:select
remote:open
remote:close
remote:sync
remote:state
remote:heartbeat
remote:heartbeat_ack
remote:assist_ready
remote:assist_heartbeat
```

The Android controller uses the pixel-mapped Start button as a remote-menu
toggle: it sends `remote:open` when the menu is closed and `remote:close` when
the menu is open. Select remains a reserved no-op action for now.

The Android app sends `remote:open` after RFCOMM connects, followed by
`remote:sync` to normalize any state left by a previous session. `remote:open`
opens the OLED menu at `ASSIST` and returns `OK: remote menu opened;`, providing
a visible and transport-level connection handshake. If OLED initialization
failed during firmware startup, it instead returns `ERROR: OLED unavailable`;
the Bluetooth link can still be connected, but the remote menu is not
considered open.

While the remote lease is active, firmware sends `remote:heartbeat` over the
Bluetooth UART every 3 seconds. The Android app answers automatically with
`remote:heartbeat_ack`. Each side allows two consecutive missed heartbeat
cycles; the third consecutive miss expires the firmware lease or closes the
stale RFCOMM socket. A valid heartbeat in either direction resets that side's
miss counter. When the firmware lease expires it hides the remote menu and
returns OLED ownership to the normal exo-state renderer. The app also sends
`remote:heartbeat` every 3 seconds and expects `OK: remote heartbeat` from the
firmware.

`remote:sync` is an idempotent reconnect-recovery command. The Android app
sends it after connecting, when the Remote view is opened, and from the
`Resync OLED` button. Firmware returns the OLED to the top-level navigation
page, clears stale confirmation/result/debug pages, redraws the display, and
renews the remote heartbeat lease. It preserves motor power, Assist state, and
the selected logical Assist focus, so an interrupted app session does not leave
the OLED controller stranded or require a power cycle.

`remote:state` is a read-only snapshot used to keep the Android OLED inset
authoritative. After each remote button action, the app requests the current
firmware phase (`hidden`, `navigate`, `focus`, `confirm`, or `feedback`), menu
selection, focus selection, logical focus, and feedback text. This corrects the
local mirror if an action acknowledgement arrives late or is lost.

Confirmation pages also have a ten-second firmware timeout. If the second tap
never arrives, the OLED returns to navigation automatically rather than
remaining indefinitely on `Run <action>?`.

They are translated into a small OLED menu state machine. Motor actions remain
inside the existing `NMLHandExo` APIs, so assist ownership, explicit motor IDs,
reachability checks, and the existing Dynamixel safety paths remain in force.

The first confirmation of `ASSIST` while Assist is off runs the explicit
`remote:assist_ready` preparation macro. It re-probes reachable motors, clears
recoverable hardware faults, selects `CURRENT_POSITION`, applies a bounded
300 mA-per-motor ceiling subject to the configured whole-fleet budget, and
captures the stationary baseline. The firmware then enters `READY`; a second
`ASSIST` confirmation is required to activate assistance. The Android app sends
`remote:assist_heartbeat` every 250 ms while this preparation/Assist lease is
active, matching the firmware's one-second Assist watchdog.

The `FOCUS` menu entry opens a second navigation page containing `CLEAR` and
the six stable logical joint names `WRIST`, `THUMBADD`, `INDEX`, `MIDDLE`,
`RING`, and `PINKY`. It deliberately does not enumerate the internal
`wrist2`, `thumbrot`, or `thumbflex` motor entries. Selecting a logical joint
does not change the Assist target set; it resolves that name to the reachable
motor record for the current hand. While Assist is busy, the OLED refreshes
that record at up to 10 Hz with the state, angle/goal, effort, deflection,
moving flag, and re-arm flag. Any remote button press leaves the diagnostic
page and returns to the normal menu, so Assist can still be stopped from the
OLED. When a focus is set, the ordinary menu renders `FOCUS <joint>`; when it
is cleared, it renders only `FOCUS`.

The feature is opt-in at firmware build time:

```powershell
arduino-cli compile --fqbn OpenRB-150:samd:OpenRB-150 `
  --build-property "compiler.cpp.extra_flags=-DEXO_REMOTE_ENABLED=1" `
  src/cpp/nml_hand_exo
```

![Exo Remote OLED menu state machine](figures/exo_remote_menu.svg)
