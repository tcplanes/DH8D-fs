# Contributing

Thank you for helping with DH8D-fs. Bug reports, corrections and code changes are welcome.

## Reporting a problem

Open an issue, one problem per issue, and write:

- the version of the aircraft (for example RC-12.1) and the simulator (MSFS 2024 or MSFS 2020)
- what you did, what happened and what you expected
- the phase of flight and the settings that matter (flaps, power, autopilot modes, options on the tablet)
- a screenshot, if it is something you can see

The aircraft writes a log that often shows the cause. With the Steam version of the simulator it is here:

| Simulator | File |
|---|---|
| MSFS 2024 | `%APPDATA%\Microsoft Flight Simulator 2024\WASM\MSFS2024\dh8d-fs\work\native_log.txt` |
| MSFS 2020 | `%APPDATA%\Microsoft Flight Simulator\Packages\dh8d-fs\work\native_log.txt` |

Read the log before you attach it and delete personal data, such as your SimBrief ID. Never post your Hoppie logon code, passwords or keys.
Attach only the log, not the other files in that folder: they hold your settings.

## Changing the code

| Folder | Contents |
|---|---|
| `native/src/dh8d-fs` | aircraft systems, displays and tablet |
| `native/src/sys/avx` | flight management system |
| `project` | textures, sounds, liveries, configuration and ground services profile |

1. For a larger change, open an issue first, so that nobody works on the same thing twice.
2. Compile with `native/build/probe.sh` (needs the MSFS 2024 SDK and Node.js). It must finish without errors.
3. Try the change in the simulator, with the engines running and from cold and dark.
4. Open a pull request with one topic. Say what changed, why, and what you tested.

Please keep the names of variables, parts and files as they are: the model, the sounds and saved settings depend on them.
Do not add packages, compiled modules or other generated files.

## Liveries

Liveries will not be added to the base package. I highly encourage sharing liveries on other websites that allow it, similar to how the
[Tu154M-fs](https://github.com/tcplanes/Tu154M-fs) project is run. The paint kit is in the release.

## What cannot be accepted

- Unlicensed or not properly licensed files. This also applies for files altered with AI usage. Disclosure of AI is required if PR is created with the use of AI, and all supplied materials must be appropriately licensed.
- text or pictures copied from manuals
- photos, sounds or fonts without a licence that allows sharing them; name the author and the licence
- personal data of anyone

By sending a contribution you confirm that it is your own work, or that you may share it, and that it may be published as part of DH8D-fs
under the GNU GPL v3.0.
