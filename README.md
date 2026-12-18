# Navico Autopilot plugin for OpenCPN

Controls a Navico autopilot computer (B&G and Simrad NAC-1, NAC-2, NAC-3,
AC12, AC42) directly over NMEA 2000:

- Standby, Auto (heading hold), Wind, Nav (with the confirmation a pilot
  keypad gives), No Drift, tack and gybe in Wind;
- course changes of -10, -1, +1 and +10 degrees (in Wind mode they move the
  wind angle); in standby the same buttons steer non-follow-up;
- shows the pilot mode, heading, set heading or wind angle, rudder angle,
  boat speed, the waypoint the pilot steers to and the pilot's alarms (also
  as OpenCPN notifications);
- reads and changes the settings of the pilot computer (steering profiles,
  wind mode, tack, installation values behind an extra step), with a
  snapshot before each change and a way back to an earlier snapshot.

What changed in the latest version: [.github/release-notes.md](.github/release-notes.md),
also shown with each test build on the [Releases](../../releases) page.

Status: **beta**. Tested so far:

| Platform | OpenCPN | Tested against |
|---|---|---|
| macOS (arm64; x86_64 under Rosetta) | 5.14.2 | B&G NAC-3 on a boat, and a simulated gateway |
| Linux flatpak, Raspberry Pi 5 (aarch64) | 5.14.0 | B&G NAC-3 on a boat |
| Windows (32-bit build) | 5.14.2 | simulated gateway; a tester on a boat |
| Android (arm64, armhf) | | builds, not tested |

On the NAC-3, Standby, Auto, Wind, No Drift and the course changes were
followed. Nav was sent but the pilot stayed in Auto (no active route at the
time); not yet confirmed. AC12/AC42 and NAC-1/2 have not been tried. Reports
are welcome.

## Installing a test build

There are two ways. Either way, enable the plugin afterwards and choose the
NMEA 2000 connection in its preferences.

**From the Alpha or Beta catalog.** The plugin is in OpenCPN's Alpha plugin
catalog and is being added to the Beta catalog, not yet to the default
(master) catalog. OpenCPN only lets you switch catalogs in expert mode:

1. Quit OpenCPN and add the line `CatalogExpert=1` to the `[PlugIns]`
   section of `opencpn.conf`.
2. Start OpenCPN and choose Options, Plugins, **Settings...**. Set
   "Catalog channel" to **Beta** (or **Alpha**, as long as the plugin is
   not in Beta yet) and press Done.
3. Press **Update Plugin Catalog**. Navico Autopilot now appears in the
   plugin list; select it and press **Install...**.

These catalogs also offer test versions of other plugins. To go back,
set the channel to master and update the catalog again.

**From a file.** Test builds are on the [Releases](../../releases) page.
Download the tarball for your system (the release notes say which), then in
OpenCPN choose Options, Plugins, **Import plugin...** and pick the file
without unpacking it.

Please report results, good or bad, with the "Test report" issue form.
For a problem, "Report a problem" in the plugin settings opens an issue
with the versions and the plugin's last log lines already filled in. Read
it before you submit it: addresses, tokens and user names are left out, but
names of routes, boats or devices can still be in it.
Reports for Nav with an active route, AC12/AC42, NAC-1/2 and Android are
especially useful.

## How it works

The plugin uses only OpenCPN's own NMEA 2000 API (`GetActiveDrivers`,
`RegisterTXPGNs`, `WriteCommDriverN2K` and N2K listeners). It does not need
any CAN hardware of its own: any NMEA 2000 connection through which OpenCPN
can transmit works, for example a Yacht Devices or Actisense gateway on the
network, an Actisense NGT-1, or SocketCAN on Linux.

### Other ways to the pilot

The connection in the settings can also be one of these (since 0.1.2;
tested on board with a B&G NAC-3, NMEA 0183 through a software converter,
not yet with a MiniPlex):

- **NMEA 0183 with NMEA 2000 wrapped in $PCDIN or $MXPGN.** Each NMEA 0183
  connection of OpenCPN (input and output) is offered twice, as
  "$PCDIN (SeaSmart)" and "$MXPGN (MiniPlex)". The plugin wraps and unwraps
  the same Navico messages itself (`src/wrap0183.cpp`), so everything works,
  settings included. It needs a gateway that passes *all* PGNs this way, such
  as a ShipModul MiniPlex-3 ($MXPGN); in MPX-Config3 that setting is called
  "all RX and TX". Yacht Devices gateways do not: on their
  NMEA 0183 servers they wrap only engine, transmission, tank, battery and
  switch PGNs (tables 1 and 2 of the YDWG-02 manual), so for a Navico pilot
  they need their RAW server, which is the NMEA 2000 way above.
- **A Signal K server.** OpenCPN's own Signal K connection only reads, and
  plugins cannot write through it, so the plugin talks to the server itself
  over HTTP (address in the settings, `src/signalk_client.cpp`). It reads
  `steering.autopilot.*` and `steering.rudderAngle` twice a second and turns
  them into the messages the pilot sends on the bus (`src/sk_bridge.cpp`), so
  the panel works as usual. Commands go as PUT requests:
  - with the server plugin `signalk-simnet-pilot-state`:
    `steering.autopilot.actions.command` and `.nfu` (NFU works);
  - otherwise with `signalk-autopilot` (Simrad provider):
    `steering.autopilot.state`, `actions.adjustHeading` and `actions.tack`
    (no NFU).

  Not available through Signal K: confirming NAV, the pilot settings window,
  acknowledging alarms. The server does not say the pilot's model: the panel
  shows "Simnet" with signalk-simnet-pilot-state, else the provider of
  signalk-autopilot (for example "simrad"); through signalk-autopilot the
  plugin also controls pilots of other makes. Plain HTTP only (no HTTPS), so
  the token is sent unencrypted: use it on the boat's own network. A status
  request waits at most 1 s for the server, a command 3 s; a command without
  an answer in time is reported as such, not as "not reachable", as the
  server may have carried it out. A non-follow-up stop goes ahead of
  everything still waiting to be sent.
  A server with security needs a token: "Request access" in the settings
  sends an access request, which the server's administrator approves
  (Security, Access Requests); the token is stored in OpenCPN's config.

**Requires OpenCPN 5.14 or later** for network gateways (Yacht Devices RAW,
Actisense RAW ASCII). In OpenCPN 5.12 the network N2K driver numbers its
fast-packet frames wrongly, so every second command is lost: a receiver
following the standard drops it. Fixed in 5.14. The plugin is built against plugin API
1.20 (OpenCPN 5.12) for notifications, so OpenCPN 5.10 and older do not load
it. The Android build stays on API 1.18, as the Android OpenCPN library has
no 1.20; there the alarms show in the panel only.

OpenCPN does not transmit over an NMEA 2000 network connection that uses UDP
([OpenCPN#5564](https://github.com/OpenCPN/OpenCPN/issues/5564)): the plugin
then shows the pilot but cannot control it, and says "UDP: read only" in its
settings and panel. Use TCP for the gateway.

### Safety

- The plugin sends **no heartbeat**. Each button press sends one PGN 130850;
  confirming NAV sends two (see below). The only repeated command is
  non-follow-up: while a course button is held in standby, the direction is
  repeated every 0.5 s, as the NAC-3 stops by itself about 2.5 s after the
  last one; on release, when the panel closes or OpenCPN loses focus, it sends
  stop three times, 0.1 s apart.
- Requests: once per connection (and when you open the settings) one ISO
  request for address claims to all devices (one frame back from each). On
  serial and SocketCAN connections also a request for product information to
  each autopilot and rudder sensor that answers, not to the whole bus. Not on
  network gateways: OpenCPN's network driver keeps 126996 to itself, so the
  answer would not reach the plugin.
- STBY can be pressed whenever a pilot is selected, even without recent data.
- In standby the course buttons steer non-follow-up; in Auto, Wind and No
  Drift they change course. Which of the two follows the mode the pilot last
  reported (twice a second on a NAC-3).
- TACK opens one window at a time and sends only if the pilot is still in
  Wind mode when you confirm.
- Autopilot and rudder sensor are chosen automatically (the most likely one if
  there are several) and can be overruled in the settings. When the automatic
  choice changes (for example once the devices' NAMEs are known), the panel
  shows nothing of the previous pilot until the new one reports.
- The plugin listens on all NMEA 2000 connections (and, when $PCDIN or
  $MXPGN is chosen, to those sentences on all NMEA 0183 connections), but
  sends only on the chosen one. If that
  connection is gone, it sends nothing and says so; without a choice it uses
  the only NMEA 2000 connection, if there is exactly one.
- Every command and request is written to the OpenCPN log with its bytes.

## Protocol

| Sent | PGN 130850, priority 2, destination 255 |
|---|---|
| Standby | `41 9F <pilot> FF FF 0A 06 00 FF FF FF` |
| Auto | `41 9F <pilot> FF FF 0A 09 00 FF FF FF` |
| Wind | `41 9F <pilot> FF FF 0A 0F 00 FF FF FF` |
| Nav | `41 9F <pilot> FF FF 0A 0A 00 FF FF FF` |
| No Drift | `41 9F <pilot> FF FF 0A 0C 00 FF FF FF` |
| -1 / +1 | `41 9F <pilot> FF FF 0A 1A 00 02/03 AF 00 FF` |
| -10 / +10 | `41 9F <pilot> FF FF 0A 1A 00 02/03 D1 06 FF` |
| Confirm (NAV) | `41 9F <pilot> FF FF 0A 1C 00 FF FF FF`, then Nav |
| Tack / gybe (WIND) | `41 9F <pilot> FF FF 0A 11 00 00 FF FF FF` |
| NFU port / stbd / stop | `41 9F <pilot> FF FF 02 0D 00 04/05/FF 00 00 00` |

`41 9F` is manufacturer 1857 (Simrad), industry marine. `<pilot>` is the bus
address of the autopilot. Byte 7 must be `00`; a NAC-3 ignores the command
when it is `FF` (canboat calls this byte "spare"). Direction 2 is port,
3 starboard; the angle is in 0.0001 rad.

**NAV needs a confirmation.** After Nav the pilot reports its mode with bit 7
set (`88 00` from standby, `90 00` from auto) and waits 10 s. A Triton2 keypad
confirms with event `0x1C` directly followed by Nav; the pilot then reports
`40 00` (Nav). Without valid navigation data on the bus (129283/129284 all "no
value") the pilot echoes Nav but stays where it is and raises "Navigation data
missing". The plugin shows its own confirmation window for this (measured on a
NAC-3, 13 Nov 2026).

Received: 65305 (pilot mode, report `0A`; status, report `02`), 130851 (a
literal echo of each command the pilot executed, 25-55 ms later), 130850 with
byte 4 = `01` and 130856 (pilot alarms and their text), 127237 (heading to
steer), 65341 (set wind angle), 127245 (rudder angle, bytes 4-5, positive =
starboard), 130306 (apparent wind), 129284 (bearing and distance to the
waypoint), 128259 (speed through the water, unless SOG is chosen),
60928 and 126996 (NAME and model ID, to recognise devices), 129285 (the
waypoints of the plotter's route, for the name of the destination in
129284 bytes 20-23; a Zeus sends the names empty). The
actual heading, variation and SOG come from OpenCPN's NavData event; the
magnetic heading as the sensor sent it from SetPositionFixEx. OpenCPN's
route messages (OCPN_RTE_ACTIVATED, OCPN_WPT_ACTIVATED, OCPN_WPT_ARRIVED,
OCPN_RTE_DEACTIVATED, OCPN_RTE_ENDED) give the waypoint OpenCPN steers to
and a short note on arrival.

**Pilot settings.** The NAC-3 keeps its settings itself and answers reads
over the Simnet key value channel, PGN 130845: `41 9F <device> 00 FF FF
<group> <param lo hi> <op> <value, 4 bytes LE>` with op 0 read, 1 set, 2
reply. It answers reads from a Yacht Devices gateway too (measured 13 Nov
2026). The rudder calibration (09/01, 09/02) lives on the rudder feedback
node, not on the pilot. A set uses instance `FF` and pads a 2-byte value
with `FF`, as a Triton2 does; the pilot replies with the value it took.
The plugin reads the known settings when the settings window opens, one
request at a time (the next after the answer or 1.5 s, an unanswered one is
asked up to twice more), and changes a setting only after a confirmation;
after a change it reads all settings again. Boat
type, drive voltage and rudder calibration are read only.

**Steering profiles.** Byte 3 of 130845 is an instance. A NAC-3 set to
Sail keeps some settings per steering profile, instances 0 to 5 (names in
130846 under 18/8008: ENGINE, REACH, RUN, BEAT, WORK4, WORK5); instance FF
answers with the active profile. A Triton2 shows instance 0 as "Low speed"
and 1 as "High speed", with 1A/10 turn rate, 1A/0D rudder gain, 1A/0F
counter rudder, 1A/0E autotrim, 18/79 init rudder (0 actual, 1 midships),
18/7A rudder limit, 18/78 off heading limit (0 = off), 1B/11 track
response, 1B/81 track approach angle and 1B/0C course change confirm angle
(0 = off). It writes such a value with the instance of the
profile (`41 9F 04 01 FF FF 1A 0E 00 01 54 01 FF FF`), and the pilot answers
with that instance. The "Low" profile in group 19 that other sources name
does not answer on this NAC-3. After a change the NAC-3 sends the values of
all instances, so the plugin keeps replies per instance.

Further keys, found by changing them on a Triton2 while listening (13 Nov
2026): 14/63 minimum rudder (0.0001 rad), 14/61 drive engage (0 clutch,
1 auto; the Triton2 also sets bits 5 and 6 of 14/09). Wind mode is 1C/09: mode in bits 0-2
(1 apparent, 2 true, 4 auto); the Triton2 writes it with 0x18 added. Manual
speed is 18/91 (0.01 m/s). Of all changes on 13 Nov 2026 only those in the
drive group made the pilot report another key by itself: the deadband
updates bit 7 of 14/09, drive engage and bits 5/6 of 14/09 follow each
other.

**Snapshots.** Before the first change in the settings window, and before
going back to an earlier state, the plugin stores the settings as text
(`pilot 1B/000C 01 5236`: node, key, instance, raw value) in OpenCPN's data
folder under `plugins/navico_autopilot_pi/snapshots`. Going back sends only
the values that differ and that the plugin may change, one at a time.

**Which device is the pilot.** A NAC-3 claims several addresses; only the
part with function 150 (autopilot) follows 130850. The plugin takes the source
of 65305 "Mode" reports from an AC or NAC (model byte `00` or `64`). A B&G
keypad also sends 65305, but as requests (report `03` and `0B`); those are
ignored. With more than one candidate the plugin prefers one with manufacturer
Navico in its NAME (an emulated pilot claims another make), then a NAC.

**Rudder sensor.** Several devices may send 127245: a NAC-3 sends both a real
and a "virtual" rudder feedback with the same make and function, and a pilot
also sends 127245 without a position. The plugin prefers a rudder feedback
unit (function 155) of the pilot's make whose model ID does not say
"virtual"; without model IDs (network gateways, see above) the lowest address.
The choice can be overruled in the settings and is stored by NAME.

Sources: canboat (`docs/canboat.json`), recordings of a B&G Triton2 pilot
keypad and a NAC-3 on a real boat, and the notes in the `autopilot` branch of
TwoCan (no code taken from it).

## Building

Like other catalog plugins built from the shipdriver_pi templates, see
[INSTALL.md](INSTALL.md). On macOS:

```
git submodule update --init opencpn-libs
mkdir build-osx && cd build-osx
cmake -DCMAKE_BUILD_TYPE=Release "-DOCPN_TARGET_TUPLE=darwin-wx32;10;universal" ..
make tarball
```

Without a wxWidgets 3.2 installation the template tries to build wxWidgets
3.2.4 into `cache/`. With Xcode 26 that fails (its bundled libpng includes
`<fp.h>`, which no longer exists); building wxWidgets 3.2.12 with
`./configure ... --prefix=<repo>/cache` and a one-line `fp.h` that includes
`<math.h>` on the include path works.

Unit tests (no wxWidgets needed):

```
c++ -std=c++17 -Isrc test/test_simnet.cpp src/simnet.cpp src/pilot_state.cpp \
  src/pilot_settings.cpp src/route_info.cpp -o test_simnet && ./test_simnet
```

## Translations

The texts in the code are English. Translations come from the plugin's own
catalog (`opencpn-navico_autopilot_pi`) only: `src/translate.h` redefines
`_()` with that domain, so the plugin neither takes nor changes the
translations of OpenCPN or other plugins. Texts in tables (the settings) are
marked with `N_()` and translated when shown. The template is
`po/navico_autopilot_pi.pot` (`make navico_autopilot-pot-update`); a
language is a `po/<lang>.po` file. Dutch is included.

## Continuous integration

`.github/workflows/build.yml` builds every catalog target on GitHub Actions:
flatpak (x86_64, aarch64), Debian bookworm/trixie/forky (x86_64, arm64),
macOS universal, Android (arm64, armhf) and Windows (Win32, x64). Each run
keeps the tarballs as workflow artifacts. Upload to Cloudsmith and the catalog
metadata push only happen when the `CLOUDSMITH_API_KEY` secret is set. A tag
(for example `v0.1.4-alpha`) also creates a GitHub release with all tarballs
and their catalog metadata (`.xml`, with the tarball URL pointing at that
release); tags with a hyphen become a pre-release. Those `.xml` files go to
the [OpenCPN/plugins](https://github.com/OpenCPN/plugins) repository by pull
request, against `Alpha` or `Beta` (v0.1.1-alpha: OpenCPN/plugins#1487).

## Testing without a boat

`test/` describes testing against a simulated Yacht Devices gateway with a
NAC-3 (a small Node.js program), against a simulated gateway that speaks
$PCDIN or $MXPGN (`test/sim/wrap0183_sim.js`), and against a local Signal K
server.

## How this plugin was made

The code was written with an AI coding assistant (Claude, by Anthropic), under
the direction of the maintainer, who owns the boat it was tested on; commits
say so in a `Co-Authored-By` line. The protocol bytes do not come from the
assistant but from canboat and from recordings of a real bus (B&G Triton2
pilot keypad and NAC-3), and every command was checked against a simulated
gateway before it was tried on the boat, with the maintainer at the helm.

## License

GPL-3.0-or-later, see [COPYING](COPYING). The build system comes from the
shipdriver_pi templates (GPL-3.0-or-later).
