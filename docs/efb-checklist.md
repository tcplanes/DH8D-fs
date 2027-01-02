# EFB Checklist app

The tablet Checklist app runs a normal checklist the crew can tick off, section by section. The built-in list is only a short placeholder. It is not a real checklist and not true to life. Add your own list as a file.

This checklist is for home flight simulation only. It is not for real-world flying.

## Choosing a provider

Settings > Accounts > Checklist provider picks the list. The choice is made only there, because it is saved with the livery.

The choice is saved for the livery loaded now. Another livery can use another provider. The saved map is `chk_prov` in `dh8d_efb.cfg`, as `livery=provider` pairs separated by `;`. The livery key is the same plain livery name the cabin light uses.

If the saved provider file is missing, the tablet uses the built-in placeholder until that file is back or another provider is chosen.

Prev and Next sit under the Sections list and change section. The up and down arrows and Mark sit to the left of Clear All. Clear All clears the ticks on the current checklist only. The arrows move the focus bar from one checklist item to the next. Header and note lines are not focus items. Mark checks off the focused item and moves to the next item. A long section shows part of the list at a time. The scroll bar, or the mouse wheel, moves the list. When the focus is on the last visible item, Mark or the down arrow scrolls so the item just left stays at the top and the new focused item is the second item. After the last item, the list shows "checklist complete - Advance to next checklist". Next on that line marks every item in the current checklist complete, then opens the next section and puts the focus on its first checklist item. The section list and that page title read Abbreviations / Reset. That page has no complete line. On that page, Clear All, the arrows, and Mark are greyed out. Ready for Turnaround clears every checklist tick and puts the focus back on the first checklist item.

A checklist item has a tick box. A header or note line, such as Passing 10'000 ft or Start Boarding, has no tick box and is drawn as a bar. The bar uses the same accent colour as Mark. On the green theme that bar is green. The section count and the total count only checklist items.

The checklist text is a little larger and bold. In the Sections list, a long name is shortened so it stays clear of the count.

## Import folder

Put checklist files in the simulator work folder of this aircraft:

| Simulator | Folder |
|---|---|
| MSFS 2024 | `%APPDATA%\Microsoft Flight Simulator 2024\WASM\MSFS2024\dh8d-fs\work\checklists` |
| MSFS 2020 | `%APPDATA%\Microsoft Flight Simulator\Packages\dh8d-fs\work\checklists` |

Create the `checklists` folder if it is not there. Then open Settings > Accounts and tap **Reload files**, or load the aircraft again.

The tablet reads:

- every name listed in `index.txt`, one file name per line
- if `index.txt` is missing: `checklist.json`, `checklist.csv`, and `01.json` / `01.csv` through `16.json` / `16.csv`

A file whose `provider` is `Placeholder` replaces the built-in list. Any other provider name is added to the provider list.

Keep each file under 64 KB. Use letters, digits, spaces, `.`, `_` and `-` in file names.

## JSON format

UTF-8. One checklist per file.

```json
{
  "provider": "Example Carrier",
  "title": "NORMAL CHECKLIST",
  "credit": "Example Carrier",
  "source": "https://example.invalid/checklist.pdf",
  "sections": [
    {
      "name": "PRE START",
      "items": [
        {"challenge": "PARKING BRAKE", "response": "SET"},
        {"note": "Request clearance"},
        {"ref": "PFD = Primary Flight Display"}
      ]
    }
  ]
}
```

| Field | Meaning |
|---|---|
| `provider` | Name shown in Settings, and at the top of the Checklist app. Required. |
| `title` | Checklist title. Optional. |
| `credit` | Who wrote the list. Optional. Defaults to `provider`. |
| `source` | URL or short source note. Optional. |
| `sections` | Ordered list of sections. Required. |
| `name` | Section title. |
| `challenge` | Left-hand item. `response` may be empty for a flow step. |
| `note` | A header or gate in the flow, such as Passing 10'000 ft. Shown as a bar. Not tickable, and not counted. |
| `ref` | A read-only line, such as an abbreviation. Not tickable, and not counted. |

## CSV format

UTF-8. One checklist per file. Commas inside a value need double quotes.

```csv
provider,Example Carrier
title,NORMAL CHECKLIST
credit,Example Carrier
source,
section,PRE START
item,PARKING BRAKE,SET
item,DOORS,CLOSED
note,Request clearance
ref,PFD = Primary Flight Display
section,AFTER LANDING
item,FLAPS,RETRACTED
```

| Row | Meaning |
|---|---|
| `provider,name` | Provider name. Required, before the first section. |
| `title,text` | Optional title. |
| `credit,text` | Optional credit. |
| `source,text` | Optional source. |
| `section,name` | Starts a section. |
| `item,challenge,response` | A checklist item. Response may be empty. |
| `note,text` | A header or gate. Shown as a bar. Not tickable, and not counted. |
| `ref,text` | A read-only line. Not tickable, and not counted. |

A sample file is `docs/checklists/example-carrier.csv`.
