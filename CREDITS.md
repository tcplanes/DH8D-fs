# DH8D-fs - credits and licences

DH8D-fs (for Microsoft Flight Simulator 2024 / 2020) by tcplanes.

## Licence of DH8D-fs - GNU GPL v3.0

Copyright (C) 2026 tcplanes and the authors named below.

DH8D-fs is free software: you may use it, change it and pass it on under the terms of the GNU General Public License, version 3 (GPL-3.0). It comes
without any warranty. The full licence text is in `COPYING.txt`. Files listed below under another licence keep that licence.

- Source of DH8D-fs: https://github.com/tcplanes/DH8D-fs

## Tu154M-fs - GNU GPL v3.0

DH8D-fs builds upon Tu154M-fs,the flight management system, the drawing of the displays and the
core of the systems module started from its code, and the flight model rests on the experience from it.

- Source of Tu154M-fs: https://github.com/tcplanes/Tu154M-fs

## Aircraft model - based on the FlightGear DHC-8, GNU GPL

The first versions of DH8D-fs ran on top of the FlightGear DHC-8 aircraft, which gave the initial measurements

<img width="2048" height="1054" alt="image" src="https://raw.githubusercontent.com/tcplanes/DH8D-fs/main/docs/readme/cockpit_early_build.webp" />
Early development build with some systems functioning, and general cockpit modelling done.
<img width="1600" height="1000" alt="image" src="https://raw.githubusercontent.com/tcplanes/DH8D-fs/main/docs/readme/cockpit_first_renders.webp" />
Initial cockpit renders.

(DHC-8 for FlightGear, GNU General Public License version 2 or, at your option, any later version). Since then we took new measurements,
reshaped the model after them and made most of it new in 2026: the cockpit, the passenger cabin, the landing gear, the details of the outside and the textures.
Still based on the FlightGear model, in a changed form: the skin of the fuselage, fin, tailplane and doors (about 9 % of the outside model),
parts of the wing, engine nacelles, gear doors and propellers, the layout and some line work of the outside paint sheets, a few faces of the cockpit
shell and one texture (`front_pedestal.png`).
So its first authors are named here, and the model stays under the GNU GPL. DH8D-fs uses the FlightGear DHC-8 under version 3 of that licence.

- Source of the FlightGear DHC-8: https://sourceforge.net/p/flightgear/fgaddon/HEAD/tree/trunk/Aircraft/DHC-8/ (files: https://svn.code.sf.net/p/flightgear/fgaddon/trunk/Aircraft/DHC-8/)
- Source of the changed model (glTF) and its textures: in the [DH8D-fs repository](https://github.com/tcplanes/DH8D-fs), folder `project`.

FlightGear DHC-8 main authors:
- MaverickAlex - original author of the Dash8 Q300
- Florian K - 3D work (cockpit, exterior)
- Bea Wolf (D-ECHO) - systems, instruments, FDM, 3D
- Joshua Davidson (Octal450) - FDM work
- Andreas Spiekermann - wing fairing

With thanks to Thalass (C-THAL) for images and measurements of real DHC-8 aircraft, and to all other contributors listed in the
FlightGear DHC-8 README.

## Fonts - SIL Open Font License 1.1

- Inter (The Inter Project Authors) - `Inter-OFL.txt`
- JetBrains Mono (The JetBrains Mono Project Authors) - `JetBrainsMono-OFL.txt`
- DH8D EFIS and DH8D Legend display faces (the DH8D-fs project) - `DH8DEFIS-OFL.txt`, `DH8DLegend-OFL.txt`
- Liberation Sans 2.00.1 (Red Hat, Inc.; digitized data Google Corporation), used for baked panel lettering and, as outlines, for the registration plate (`regplate_glyphs.gen.h`) - `Liberation-OFL.txt`
- Nunito (The Nunito Project Authors), outlines of a few letters, used for the lettering of the tcplanes livery

## Cat pictures (html_ui, DATA/assets/extra)

Videos from Wikimedia Commons, cut, cropped and scaled, joined into loops, put together as picture sheets with 256 colours (cat04 and
cat09 also made brighter). Each sheet stays under the licence of its video.

| File | Title | Author | Licence | Source |
|---|---|---|---|---|
| cat01.png | Cat Jumpscare | Panini! | [CC0 1.0](https://creativecommons.org/publicdomain/zero/1.0/) | https://commons.wikimedia.org/wiki/File:Cat_Jumpscare.webm |
| cat02.png | Cat in a Bag | Roger Braunstein | [CC BY 2.0](https://creativecommons.org/licenses/by/2.0) | https://commons.wikimedia.org/wiki/File:Cat_in_a_Bag.webm |
| cat03.png | Salto - Cat Jump | Record 124 | [CC BY 3.0](https://creativecommons.org/licenses/by/3.0) | https://commons.wikimedia.org/wiki/File:Salto_-_Cat_Jump.webm |
| cat04.png | Cat yawning in slow motion | Grendelkhan | [CC BY-SA 4.0](https://creativecommons.org/licenses/by-sa/4.0) | https://commons.wikimedia.org/wiki/File:Cat_yawning_in_slow_motion.webm |
| cat05.png | Cat kneading blanket in slow motion.gk | Grendelkhan | [CC BY-SA 4.0](https://creativecommons.org/licenses/by-sa/4.0) | https://commons.wikimedia.org/wiki/File:Cat_kneading_blanket_in_slow_motion.gk.webm |
| cat06.png | Cat eating peas | Turbojet | [CC BY-SA 4.0](https://creativecommons.org/licenses/by-sa/4.0) | https://commons.wikimedia.org/wiki/File:Cat_eating_peas.ogv |
| cat07.png | Cat reacting to a fish tank | Danmation | [CC BY 3.0](https://creativecommons.org/licenses/by/3.0) | https://commons.wikimedia.org/wiki/File:Cat_reacting_to_a_fish_tank.webm |
| cat08.png | Cat relaxing on a sofa | Ivan Kurmanov | [CC BY 2.0](https://creativecommons.org/licenses/by/2.0) | https://commons.wikimedia.org/wiki/File:Cat_relaxing_on_a_sofa.webm |
| cat09.png | Cat playing with a laser pointer | Clément Bucco-Lechat | [CC BY-SA 3.0](https://creativecommons.org/licenses/by-sa/3.0) | https://commons.wikimedia.org/wiki/File:Cat_playing_with_a_laser_pointer.webm |
| cat10.png | Cat Plays | Riverarvi | [CC BY-SA 4.0](https://creativecommons.org/licenses/by-sa/4.0) | https://commons.wikimedia.org/wiki/File:Cat_Plays.webm |

## Sound recordings - CC BY 3.0

Parts of these sound files are cut from the recordings below. Changes: cut, mixed to mono, filtered, resampled, level-flattened, looped and layered with computed sounds.
The files keep the licence of the recording.

| package files | recording | author | licence |
|---|---|---|---|
| dh8d_e_prop_hi, dh8d_e_prop_hi_b, dh8d_e_exh, dh8d_e_exh_b | ["All Nippon Airways DHC-Q400 Eco Bon Itami Airport takeoff"](https://commons.wikimedia.org/wiki/File:All_Nippon_Airways_DHC-Q400_Eco_Bon_Itami_Airport_takeoff.ogv), Wikimedia Commons | RUNWAY FUN Aviation & Military & plus | [CC BY 3.0](https://creativecommons.org/licenses/by/3.0/) |
| dh8d_roll_int, dh8d_m_unlock_int, dh8d_m_door_open_int, dh8d_m_mdoor_close_int, dh8d_m_ndoor_close_int, dh8d_m_mdown_int, dh8d_m_ndown_int, dh8d_m_mup_int, dh8d_m_nup_int, dh8d_m_touch_ext, dh8d_m_wiper_rev, dh8d_m_gl_pull, dh8d_m_gl_gate, dh8d_m_gl_held, dh8d_m_gl_sol, dh8d_m_pl_*, dh8d_m_gust_*, dh8d_m_tpull, dh8d_m_tpush, dh8d_m_trot, dh8d_m_hatch, dh8d_m_yoke_stop, dh8d_m_relay, dh8d_m_lock_ext, dh8d_m_door_ext, dh8d_m_pusher, dh8d_m_card, dh8d_aw_shaker | ["DHC-8 Q400 - Picturesque ILS 30 approach view from cockpit - Ljubljana (LJU)"](https://commons.wikimedia.org/wiki/File:DHC-8_Q400_-_Picturesque_ILS_30_approach_view_from_cockpit_-_Ljubljana_(LJU).webm), Wikimedia Commons | Michał Wąsikowski | [CC BY 3.0](https://creativecommons.org/licenses/by/3.0/) |

## Recorded clicks - Pixabay Content License

These files are recorded clicks, cut and mixed with a computed panel sound. They are under the [Pixabay Content License](https://pixabay.com/service/license-summary/), **not** under the
GNU GPL: they may be used as part of this aircraft and must not be taken out of it, sold or passed on by themselves. They are only in the releases. The repository
holds computed stand-ins with the same file names, which are licensed as the project.

| package files | author on Pixabay |
|---|---|
| dh8d_m_cl_*, dh8d_m_fl_*, dh8d_m_park_*, dh8d_m_key_*, dh8d_m_fge_*, dh8d_m_pot_brt2, dh8d_m_pot_temp, dh8d_m_pot_wx | freesound_community |
| dh8d_m_enc_1..8, dh8d_m_pot_brt, dh8d_m_pot_tune | koiroylers |
| dh8d_m_fgd_*, dh8d_m_fgu_*, dh8d_m_fgk_* without rud and splr | pixels98 |
| dh8d_m_knob_* | u_y3wk5ympz8, koiroylers |

## Boarding music - CC BY 4.0

"Airport Lounge" (dh8d_cm_airport_lounge) by Kevin MacLeod, [incompetech.com](https://incompetech.com), licensed under [Creative Commons: By Attribution 4.0](https://creativecommons.org/licenses/by/4.0/). Changes: mixed to one channel, filtered, made quieter, silence at both ends replaced by a short rest.

## All other sounds

| package files | origin | licence |
|---|---|---|
| dh8d_m_tog*, dh8d_touch_*, dh8d_rwy_thump, dh8d_aw_ap_disc, dh8d_aw_alt_alert and the dh8d_vo_* calls that are not in the next row | Own recorded videos and materials. | as the project |
| dh8d_vo_adjust_vs, dh8d_vo_approaching_minimums, dh8d_vo_clear_of_conflict, dh8d_vo_climb, dh8d_vo_climb_crossing, dh8d_vo_climb_now, dh8d_vo_descend, dh8d_vo_descend_crossing, dh8d_vo_descend_now, dh8d_vo_hundred_above, dh8d_vo_increase_climb, dh8d_vo_increase_descent, dh8d_vo_maintain_vs, dh8d_vo_maintain_vs_crossing, dh8d_vo_monitor_vs, dh8d_vo_tcas_test_fail, dh8d_vo_tcas_test_ok, dh8d_vo_traffic | spoken by the Microsoft Windows speech voice "Zira" on the computer of tcplanes, voice changed and finished by tcplanes | terms of the Windows speech voice |
| parts of dh8d_e_*, dh8d_apu_*, dh8d_wind_int, dh8d_gear_air, dh8d_flap_air | recordings "Turboprop engine take off" (mycompasstv), "dash turboprop plane turning off motor" (papedo) and "airplane rumble in flight porter 18 6 12" (TRP) from Freesound | [CC0 1.0](https://creativecommons.org/publicdomain/zero/1.0/) |
| parts of the switch and lever sounds dh8d_m_* | "10 Clicks and Switches" (StarNinjas), OpenGameArt | [CC0 1.0](https://creativecommons.org/publicdomain/zero/1.0/) |

## Data and libraries

- Terrain heights for the terrain display: ETOPO1 Global Relief Model, NOAA National Centers for Environmental Information, public domain.
- The systems module draws with NanoVG and fontstash (Mikko Mononen, zlib licence) and stb_truetype and stb_image (Sean Barrett, public domain), which come with the MSFS SDK.
- The compiled module contains parts of the C and C++ libraries of the MSFS SDK's compiler: wasi-libc / musl (MIT licence) and LLVM libc++ (Apache License 2.0 with LLVM exceptions).

## Online services

The aircraft contacts two services, and only when the pilot has entered an ID and asks for it on the tablet or in the flight management system:

- SimBrief: the SimBrief user name or pilot ID and the name of this aircraft are sent to fetch the latest flight plan.
- Hoppie's ACARS (off by default): the logon code, the callsign and the messages are sent. Other users of that network can read the messages.

Nothing is sent to any other external services. Flight logging needed for OOOI reporting, MELs and failure simulation is stored locally.

## Trademarks

Aircraft type names and the names of simulators, companies and services belong to their respective owners. DH8D-fs is not affiliated with or endorsed by any
aircraft or avionics manufacturer, airline, Microsoft, Asobo Studio, SimBrief, Navigraph or Hoppie.
