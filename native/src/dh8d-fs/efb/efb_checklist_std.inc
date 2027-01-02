// built-in placeholder list (json format of docs/efb-checklist.md)
static const char kStdJson[] = R"json(
{
  "provider": "Placeholder",
  "title": "PLACEHOLDER CHECKLIST",
  "credit": "tcplanes (placeholder, not a real checklist)",
  "sections": [
    {"name": "BEFORE START", "items": [
      {"note": "Placeholder only, not a real checklist. Add your own list as a file."},
      {"challenge": "Parking brake", "response": "Set"},
      {"challenge": "Batteries", "response": "On"},
      {"challenge": "Fuel", "response": "Checked"},
      {"challenge": "Doors", "response": "Closed"}
    ]},
    {"name": "AFTER START", "items": [
      {"challenge": "Engines", "response": "Running"},
      {"challenge": "Flaps", "response": "Set"},
      {"challenge": "Lights", "response": "On"}
    ]},
    {"name": "BEFORE TAKE-OFF", "items": [
      {"challenge": "Flight controls", "response": "Free"},
      {"challenge": "Trims", "response": "Set"}
    ]},
    {"name": "AFTER TAKE-OFF", "items": [
      {"challenge": "Landing gear", "response": "Up"},
      {"challenge": "Flaps", "response": "Up"}
    ]},
    {"name": "BEFORE LANDING", "items": [
      {"challenge": "Landing gear", "response": "Down"},
      {"challenge": "Flaps", "response": "Set"}
    ]},
    {"name": "SHUTDOWN", "items": [
      {"challenge": "Parking brake", "response": "Set"},
      {"challenge": "Engines", "response": "Off"},
      {"challenge": "Lights", "response": "Off"},
      {"challenge": "Batteries", "response": "Off"}
    ]},
    {"name": "ABBREVIATIONS", "items": [
      {"ref": "Placeholder only. Add your own abbreviations here."}
    ]}
  ]
}
)json";
