## [&#9654; See how the DH8D-fs was made](https://youtu.be/F9ITOcj_8O0)

[![Video: see how the DH8D-fs was made](https://img.youtube.com/vi/F9ITOcj_8O0/maxresdefault.jpg)](https://youtu.be/F9ITOcj_8O0)

![DH8D-fs for Microsoft Flight Simulator 2020 and 2024](docs/readme/banner.webp)

# DH8D-fs

DH8D-fs is an aircraft for Microsoft Flight Simulator 2024 and 2020 by tcplanes, with its own systems, displays, flight management system and tablet.
This is not a port, alteration or a modification.

**For home flight simulation only.** Not for real-world flying, flight planning or training. Not affiliated with any aircraft manufacturer or airline.

Licences: [CREDITS.md](CREDITS.md)

## Installing

1. Download the zip for your simulator from the release: `dh8d-fs_RC-12.4_MSFS2024.zip` or `dh8d-fs_RC-12.4_MSFS2020.zip`.
2. Close the simulator and delete the previous version of the aircraft from the Community folder.
3. Unpack the zip into the Community folder. The folder `dh8d-fs` must be directly inside it.

Liveries in the package: tcplanes (default), Mewa Air, Bursztyn Regional and Blank White.

**Ground services:** the profile for the ground services add-on (doors, stops, vehicles) is inside the package. Nothing has to be copied by hand.

**Painting:** `dh8d-fs_paintkit_RC-12.4.zip` in the release has the layered template, the UV map, the aircraft as a Blender model to paint on, an example livery for both simulators and the
scripts. Start with its `README.md` (Polish: `README_PL.md`).

## What is in here

The source of the aircraft. The 3D model and the paint sheets of the outside go back in part to the FlightGear DHC-8 (see
[CREDITS.md](CREDITS.md)).

| Folder | Contents |
|---|---|
| `native/src/dh8d-fs` | aircraft systems, displays and tablet (C++, compiled to one WebAssembly module) |
| `native/src/sys/avx` | flight management system |
| `native/build` | compile script |
| `project` | MSFS 2024 package source: 3D model, textures, sounds, liveries, configuration, ground services profile |
| `project/model_parts` | two large files of the 3D model in parts |

The MSFS 2020 package is made from the same files. It is in the release.

## Building

Needs the MSFS 2024 SDK and Node.js.

1. `node project/join_model.js` puts the two large files of the 3D model together.
2. `native/build/probe.sh` compiles the systems module. Copy `dh8d-fs.wasm` to `project/PackageSources/SimObjects/Airplanes/DH8D-fs/common/panel`.
3. Build `project/DH8D-fs.xml` with the SDK package tool.
4. `node project/gsx/place.js <package folder>` puts the ground services profile into the finished package.

## How it was made, and use of AI

AI tools were used in every part below.

### Model

The model was built upon the FlightGear DHC-8, which is published under the GNU GPL (see [CREDITS.md](CREDITS.md)). It was then extended and
in large parts made new, using technical documentation and the analysis of photos of the real aircraft, including private spotting photography.
The photos were used to look at and to measure; they are not in the package.
All of the aircraft model was created with use only of appropriately licensed materials. No materials were used against their license or EULA.
All information is available under [CREDITS.md](CREDITS.md).
AI was used to build the 3D model and the textures.

### Flight model

The flight model is based on the knowledge and experience from the Tu154M-fs project. A custom test bed, run by AI on a local PC, flew numerous
scenarios in the simulator and compared the numbers with the performance of the real aircraft. The aircraft has flown 84 hours of simulated
flights to reach the current flight model. In the meantime, real-world pilots of the type helped to validate the feel of the aircraft and the
accuracy of its systems.

### Systems

The systems were built to reflect the real aircraft, on top of the experience with the flight management system of the Tu154M-fs project.
That experience made it possible to implement all systems of the DH8D-fs natively, inside the simulator. Most of the code was written with AI
assistance, which made the development faster, and was then tested in the simulator.

### Sounds

The sounds come from these sources:

- a private collection of recordings from real life: switches, touchdown, some warning tones and most of the GPWS calls
- two films of the real aircraft from Wikimedia Commons (CC BY 3.0): propeller, engine and cockpit sounds
- free recordings from Freesound and OpenGameArt (CC0): parts of the engine, wind, switch and lever sounds
- recorded clicks from Pixabay (Pixabay Content License): keys, knobs and levers, only in the releases
- a computer voice: the TCAS calls and two of the altitude calls. They are not recordings of real people
- boarding music: "Airport Lounge" by Kevin MacLeod (CC BY 4.0)

Authors, titles and licences are in [CREDITS.md](CREDITS.md). AI was used to make and cut some of the sounds.

## Contributing

Reporting problems and changing the code: [CONTRIBUTING.md](CONTRIBUTING.md).

## Licences

DH8D-fs is licensed under the **GNU General Public License v3.0** (GPL-3.0). The full text is in [COPYING.txt](COPYING.txt).

- It builds upon our own project [Tu154M-fs](https://github.com/tcplanes/Tu154M-fs) (GPL-3.0).
- The 3D model goes back in part to the [FlightGear DHC-8](https://svn.code.sf.net/p/flightgear/fgaddon/trunk/Aircraft/DHC-8/) (GPL, version 2 or later).
- Fonts, sounds and pictures under other licences, with their authors: [CREDITS.md](CREDITS.md).

"For home flight simulation only" is a safety notice, not a condition of the licence.
